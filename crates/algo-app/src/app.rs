//! The app's windows, menus and dialogs. What differs between systems is in `platform`.
//!
//! Every open graph has a window with a web view on a [`Preview`] server of its own. Everything
//! that happens (menu clicks, messages from pages, answers to dialogs) reaches [`App`] as an
//! [`AppEvent`] through the event loop. Dialogs are sheets that answer later: one that waits in
//! an event handler would stop the event loop.

use std::cell::RefCell;
use std::collections::HashMap;
use std::future::Future;
use std::path::{Path, PathBuf};
use std::rc::Rc;
use std::sync::{Arc, Mutex, PoisonError};

use algo_app::files;
use algo_app::page::{self, Message, PageItem};
use algo_app::recent::Recent;
use algo_app::start;
use algo_cli::preview::{Preview, check_graph_file, write_atomic};
use muda::{AboutMetadata, IsMenuItem, Menu, MenuEvent, MenuItem, PredefinedMenuItem, Submenu};
use rfd::{AsyncFileDialog, AsyncMessageDialog, MessageButtons, MessageDialogResult, MessageLevel};
use tao::dpi::{LogicalSize, PhysicalPosition};
use tao::event::{Event, StartCause, WindowEvent};
use tao::event_loop::{ControlFlow, EventLoopProxy, EventLoopWindowTarget};
use tao::window::{Theme, Window, WindowBuilder, WindowId};
use wry::{WebView, WebViewBuilder};

use crate::platform;

const SAVE: &str = "Save";
const DONT_SAVE: &str = "Don't Save";
const EXPORT_FAILED: &str = "The export failed";
const GUIDE: &str = "https://github.com/kanmaruean/locust#readme";
/// Web pages offer Reload in their context menu, which would drop unsaved edits. Text fields keep
/// theirs for copy and paste, and so does the terminal, a page inside the page that gets this
/// script too.
const NO_RELOAD: &str = "addEventListener('contextmenu', (e) => { \
    if (!(e.target instanceof Element && e.target.closest('input, textarea, .xterm'))) e.preventDefault(); });";

pub enum AppEvent {
    Menu(String),
    Page(WindowId, String),
    /// The file to make a new graph in.
    NewAt(PathBuf),
    OpenAt(Vec<PathBuf>),
    /// The answer to "save the changes?".
    CloseAnswer(WindowId, MessageDialogResult),
    /// An export arrived in a temporary file, or failed.
    Exported(WindowId, Option<PathBuf>),
    /// Where to put it or why it can't go there, or `None` when cancelled.
    ExportTo {
        from: PathBuf,
        to: Option<Result<PathBuf, String>>,
    },
    /// Quit, after asking about unsaved edits.
    Quit,
    /// A dialog that needs no answer closed.
    Told,
}

/// A window on a graph. The web view goes before its window, and the server last.
struct Doc {
    view: WebView,
    window: Window,
    _preview: Preview,
    path: PathBuf,
    unsaved: bool,
    /// The "save the changes?" sheet is open.
    asking: bool,
    /// The page was told to save, and the window closes once it has.
    closing: bool,
    /// File name of the export on its way.
    export_name: String,
}

struct StartWindow {
    view: WebView,
    window: Window,
    recent: Vec<PathBuf>,
}

struct App {
    proxy: EventLoopProxy<AppEvent>,
    docs: HashMap<WindowId, Doc>,
    start: Option<StartWindow>,
    focused: Option<WindowId>,
    recent: Recent,
    menus: Option<Menus>,
    /// Going through the windows with unsaved edits, to quit after the last.
    quitting: bool,
    launched: bool,
}

pub fn run(args: Vec<PathBuf>) -> ! {
    let event_loop = platform::event_loop();
    let proxy = event_loop.create_proxy();
    platform::ask_before_quitting(proxy.clone());
    let to_app = Mutex::new(proxy.clone());
    MenuEvent::set_event_handler(Some(Arc::new(move |event: MenuEvent| {
        send(&to_app, AppEvent::Menu(event.id.0))
    })));
    let mut app = App {
        proxy,
        docs: HashMap::new(),
        start: None,
        focused: None,
        recent: Recent::of_user(),
        menus: None,
        quitting: false,
        launched: false,
    };
    event_loop.run(move |event, target, flow| {
        *flow = ControlFlow::Wait;
        match event {
            Event::NewEvents(StartCause::Init) => {
                app.menus = Some(Menus::new());
                app.fill_recent_menu();
                app.open_all(&args, target);
            }
            // By now a graph the app was started with (a double click in the file manager) is open.
            Event::MainEventsCleared if !app.launched => {
                app.launched = true;
                if app.docs.is_empty() {
                    app.show_start(target);
                }
            }
            Event::Opened { urls } => {
                let paths: Vec<PathBuf> =
                    urls.iter().filter_map(|u| u.to_file_path().ok()).collect();
                app.open_all(&paths, target);
            }
            // A click on the Dock icon of the app without windows (macOS).
            Event::Reopen {
                has_visible_windows: false,
                ..
            } => app.show_start(target),
            Event::WindowEvent {
                window_id,
                event: WindowEvent::CloseRequested,
                ..
            } => app.close(window_id),
            Event::WindowEvent {
                window_id,
                event: WindowEvent::Focused(true),
                ..
            } => {
                app.focused = Some(window_id);
                app.update_menus();
            }
            Event::UserEvent(event) => app.handle(event, target),
            // Ends the terminals and removes the session files.
            Event::LoopDestroyed => app.docs.clear(),
            _ => {}
        }
        if app.is_over() {
            *flow = ControlFlow::Exit;
        }
    })
}

pub fn send(proxy: &Mutex<EventLoopProxy<AppEvent>>, event: AppEvent) {
    // It fails only once the app is on its way out.
    let _ = proxy
        .lock()
        .unwrap_or_else(PoisonError::into_inner)
        .send_event(event);
}

type Target = EventLoopWindowTarget<AppEvent>;

impl App {
    fn handle(&mut self, event: AppEvent, target: &Target) {
        match event {
            AppEvent::Menu(id) => self.menu(&id, target),
            AppEvent::Page(window, text) => {
                if let Some(message) = Message::parse(&text) {
                    self.message(window, message, target);
                }
            }
            AppEvent::NewAt(path) => self.new_graph(path, target),
            AppEvent::OpenAt(paths) => self.open_all(&paths, target),
            AppEvent::CloseAnswer(window, answer) => self.close_answered(window, &answer),
            AppEvent::Exported(window, file) => self.exported(window, file, target),
            AppEvent::ExportTo { from, to } => self.export_to(&from, to, target),
            AppEvent::Quit => self.quitting = true,
            AppEvent::Told => {}
        }
    }

    fn menu(&mut self, id: &str, target: &Target) {
        if let Some(call) = id.strip_prefix(page::PAGE_ITEM) {
            if let Some(doc) = self.focused.and_then(|id| self.docs.get(&id)) {
                let _ = doc.view.evaluate_script(&page::script(call));
            }
        } else if let Some(index) = id
            .strip_prefix("recent:")
            .and_then(|i| i.parse::<usize>().ok())
        {
            let path = self
                .menus
                .as_ref()
                .and_then(|m| m.recent_paths.get(index).cloned());
            self.open_all(path.as_slice(), target);
        } else {
            match id {
                "new" => self.ask_new(target),
                "open" => self.ask_open(target),
                "close" => self.focused.into_iter().for_each(|id| self.close(id)),
                "quit" => self.quitting = true,
                "clear-recent" => {
                    self.recent.clear();
                    self.recent_changed();
                }
                "guide" => platform::open_url(GUIDE),
                _ => {}
            }
        }
    }

    fn message(&mut self, window: WindowId, message: Message, target: &Target) {
        match message {
            Message::New => self.ask_new(target),
            Message::Open => self.ask_open(target),
            Message::Menu { id } => self.menu(&id, target),
            Message::Recent { index } => {
                let path = self
                    .start
                    .as_ref()
                    .and_then(|s| s.recent.get(index).cloned());
                self.open_all(path.as_slice(), target);
            }
            Message::Edited { unsaved } => {
                if let Some(doc) = self.docs.get_mut(&window) {
                    doc.unsaved = unsaved;
                    platform::mark_unsaved(&doc.window, &file_name(&doc.path), unsaved);
                }
                self.note_unsaved();
            }
            Message::SaveFinished { unsaved } => {
                let Some(doc) = self.docs.get_mut(&window).filter(|d| d.closing) else {
                    return;
                };
                doc.closing = false;
                if unsaved {
                    // The page says why it could not save.
                    self.quitting = false;
                } else {
                    self.remove(window);
                }
            }
            Message::Export { name } => {
                if let Some(doc) = self.docs.get_mut(&window) {
                    doc.export_name = name;
                }
            }
        }
    }

    // -----------------------------------------------------------------------------------------
    // Opening
    // -----------------------------------------------------------------------------------------

    fn open_all(&mut self, paths: &[PathBuf], target: &Target) {
        for path in paths {
            if let Err(e) = self.open(path, target) {
                self.tell(
                    &format!("“{}” could not be opened", file_name(path)),
                    &e,
                    target,
                );
            }
        }
    }

    fn open(&mut self, path: &Path, target: &Target) -> Result<(), String> {
        let path = platform::real_path(path).map_err(|e| format!("{}: {e}", path.display()))?;
        if let Some(doc) = self.docs.values().find(|d| d.path == path) {
            doc.window.set_focus();
            return Ok(());
        }
        check_graph_file(&path)?;
        let preview = Preview::start(
            &path,
            Vec::new(),
            None,
            true,
            algo_graph::default_registry(),
        )?;
        if let Some(note) = &preview.note {
            eprintln!("{note}");
        }
        let in_front = self
            .focused
            .and_then(|id| Some(&self.docs.get(&id)?.window));
        let screen = in_front
            .and_then(|w| w.current_monitor())
            .or_else(|| target.primary_monitor())
            .map(|m| m.size().to_logical(m.scale_factor()));
        let mut builder = WindowBuilder::new()
            .with_title(file_name(&path))
            .with_inner_size(window_size(screen))
            .with_min_inner_size(LogicalSize::new(720.0, 480.0))
            .with_theme(Some(Theme::Dark));
        // Not right on top of the window before it.
        if let Some(at) = in_front.and_then(|w| w.outer_position().ok()) {
            builder = builder.with_position(PhysicalPosition::new(at.x + 48, at.y + 48));
        }
        let window = platform::window(builder)
            .build(target)
            .map_err(|e| e.to_string())?;
        let id = window.id();
        self.menus
            .iter()
            .for_each(|m| platform::attach_menu(&m.bar, &window));

        // Exports land in a folder of their own first; then the app asks where they go. The
        // library does not say where a finished download is, so its address is remembered here.
        let downloads: Rc<RefCell<HashMap<String, PathBuf>>> = Rc::default();
        let started = Rc::clone(&downloads);
        let done = self.proxy.clone();
        let view = web_view(&self.proxy, id, preview.state.url())
            .with_url(preview.address())
            .with_initialization_script_for_main_only(NO_RELOAD, false)
            .with_download_started_handler(move |url, to| {
                let Ok(folder) = files::temp_folder() else {
                    return false;
                };
                *to = folder.join("export");
                started.borrow_mut().insert(url, to.clone());
                true
            })
            .with_download_completed_handler(move |url, _, ok| {
                let file = downloads.borrow_mut().remove(&url);
                if !ok {
                    file.iter().for_each(|f| files::drop_temp(f));
                }
                let _ = done.send_event(AppEvent::Exported(id, file.filter(|_| ok)));
            });
        let view = platform::build_view(view, &window).map_err(|e| e.to_string())?;

        self.docs.insert(
            id,
            Doc {
                view,
                window,
                _preview: preview,
                path: path.clone(),
                unsaved: false,
                asking: false,
                closing: false,
                export_name: String::new(),
            },
        );
        self.focused = Some(id);
        self.start = None;
        self.recent.add(&path);
        self.recent_changed();
        self.update_menus();
        Ok(())
    }

    fn new_graph(&mut self, path: PathBuf, target: &Target) {
        let made = files::with_extension(path.clone(), "json").and_then(|path| {
            let real = platform::real_path(&path);
            if real.is_ok_and(|p| self.docs.values().any(|d| d.path == p)) {
                return Err(
                    "It is open in a window. Close that first, or choose another name.".into(),
                );
            }
            let name = path.file_stem().unwrap_or_default().to_string_lossy();
            write_atomic(&path, start::empty_graph(&name).as_bytes()).map_err(|e| e.to_string())?;
            Ok(path)
        });
        match made {
            Ok(path) => self.open_all(&[path], target),
            Err(e) => self.tell(
                &format!("“{}” could not be made", file_name(&path)),
                &e,
                target,
            ),
        }
    }

    /// The window with "New graph" and "Open", in front.
    fn show_start(&mut self, target: &Target) {
        if let Some(start) = &self.start {
            start.window.set_focus();
            return;
        }
        let recent = self.recent.existing();
        let size = LogicalSize::new(if recent.is_empty() { 480.0 } else { 760.0 }, 460.0);
        let builder = WindowBuilder::new()
            .with_title("Locust")
            .with_inner_size(size)
            .with_resizable(false)
            .with_maximizable(false)
            .with_theme(Some(Theme::Dark));
        let window = platform::window(builder).build(target);
        let made = window.map_err(|e| e.to_string()).and_then(|window| {
            let view = web_view(&self.proxy, window.id(), "about:blank".into())
                .with_html(start::page(&recent));
            let view = platform::build_view(view, &window).map_err(|e| e.to_string())?;
            Ok(StartWindow {
                view,
                window,
                recent,
            })
        });
        match made {
            Ok(start) => self.start = Some(start),
            Err(e) => eprintln!("could not open the start window: {e}"),
        }
    }

    // -----------------------------------------------------------------------------------------
    // Dialogs
    // -----------------------------------------------------------------------------------------

    /// The window a dialog belongs to. Without any, the start window opens for it.
    fn dialog_window(&mut self, target: &Target) -> Option<&Window> {
        if self.docs.is_empty() && self.start.is_none() {
            self.show_start(target);
        }
        let doc = self
            .focused
            .and_then(|id| self.docs.get(&id))
            .or_else(|| self.docs.values().next());
        let start = self
            .start
            .as_ref()
            .filter(|s| doc.is_none() || self.focused == Some(s.window.id()));
        start.map(|s| &s.window).or(doc.map(|d| &d.window))
    }

    fn ask_new(&mut self, target: &Target) {
        let Some(window) = self.dialog_window(target) else {
            return;
        };
        let dialog = AsyncFileDialog::new()
            .set_parent(window)
            .set_title("New Graph")
            .set_file_name("Untitled.json")
            .add_filter("Locust graph", &["json"]);
        self.when(dialog.save_file(), |file| {
            file.map_or(AppEvent::Told, |f| AppEvent::NewAt(f.path().to_path_buf()))
        });
    }

    fn ask_open(&mut self, target: &Target) {
        let Some(window) = self.dialog_window(target) else {
            return;
        };
        let dialog = AsyncFileDialog::new()
            .set_parent(window)
            .add_filter("Locust graph", &["json"]);
        self.when(dialog.pick_files(), |files| {
            AppEvent::OpenAt(
                files
                    .unwrap_or_default()
                    .iter()
                    .map(|f| f.path().to_path_buf())
                    .collect(),
            )
        });
    }

    fn tell(&mut self, title: &str, text: &str, target: &Target) {
        // For those who started the app in a terminal, and when no window can open.
        eprintln!("{title}: {text}");
        let Some(window) = self.dialog_window(target) else {
            return;
        };
        let dialog = message_box(window, title, text).set_level(MessageLevel::Warning);
        self.when(dialog.show(), |_| AppEvent::Told);
    }

    /// Send the event `then` makes of a dialog's answer, once there is one.
    fn when<T: Send + 'static>(
        &self,
        answer: impl Future<Output = T> + Send + 'static,
        then: impl FnOnce(T) -> AppEvent + Send + 'static,
    ) {
        let proxy = self.proxy.clone();
        std::thread::spawn(move || {
            let _ = proxy.send_event(then(pollster::block_on(answer)));
        });
    }

    // -----------------------------------------------------------------------------------------
    // Exports
    // -----------------------------------------------------------------------------------------

    fn exported(&mut self, window: WindowId, file: Option<PathBuf>, target: &Target) {
        let Some(doc) = self.docs.get(&window) else {
            file.iter().for_each(|f| files::drop_temp(f));
            return;
        };
        let Some(from) = file else {
            self.tell(
                EXPORT_FAILED,
                "The file could not be written to disk.",
                target,
            );
            return;
        };
        let name = file_name(Path::new(&doc.export_name));
        let extension = name.rsplit('.').next().unwrap_or_default().to_string();
        let mut dialog = AsyncFileDialog::new()
            .set_parent(&doc.window)
            .set_title("Export")
            .add_filter(extension.to_uppercase(), &[&extension])
            .set_file_name(name);
        if let Some(folder) = doc.path.parent() {
            dialog = dialog.set_directory(folder);
        }
        self.when(dialog.save_file(), move |to| AppEvent::ExportTo {
            from,
            to: to.map(|f| files::with_extension(f.path().to_path_buf(), &extension)),
        });
    }

    fn export_to(&mut self, from: &Path, to: Option<Result<PathBuf, String>>, target: &Target) {
        // Copied, not moved: the temporary folder can be on another disk.
        let copy = |to: PathBuf| {
            files::copy_contents(from, &to).map_err(|e| format!("{}: {e}", to.display()))
        };
        let done = to.map(|to| to.and_then(copy));
        files::drop_temp(from);
        if let Some(Err(e)) = done {
            self.tell(EXPORT_FAILED, &e, target);
        }
    }

    // -----------------------------------------------------------------------------------------
    // Closing
    // -----------------------------------------------------------------------------------------

    /// Close a window, after asking if it has unsaved edits.
    fn close(&mut self, window: WindowId) {
        if self.start.as_ref().is_some_and(|s| s.window.id() == window) {
            self.start = None;
            return;
        }
        let Some(doc) = self.docs.get_mut(&window) else {
            return;
        };
        if !doc.unsaved {
            self.remove(window);
        } else if !doc.asking {
            doc.asking = true;
            doc.window.set_focus();
            let dialog = message_box(
                &doc.window,
                &format!(
                    "Do you want to save the changes to “{}”?",
                    file_name(&doc.path)
                ),
                "Your changes will be lost if you don't save them.",
            )
            .set_buttons(MessageButtons::YesNoCancelCustom(
                SAVE.into(),
                DONT_SAVE.into(),
                "Cancel".into(),
            ));
            self.when(dialog.show(), move |answer| {
                AppEvent::CloseAnswer(window, answer)
            });
        }
    }

    fn close_answered(&mut self, window: WindowId, answer: &MessageDialogResult) {
        let Some(doc) = self.docs.get_mut(&window) else {
            return;
        };
        doc.asking = false;
        // GTK answers with the kind of button, the other systems with its text.
        let pressed = |text: &str| matches!(answer, MessageDialogResult::Custom(b) if b == text);
        if pressed(SAVE) || *answer == MessageDialogResult::Yes {
            doc.closing = true;
            let _ = doc
                .view
                .evaluate_script(&page::script(page::SAVE_AND_CLOSE));
        } else if pressed(DONT_SAVE) || *answer == MessageDialogResult::No {
            self.remove(window);
        } else {
            self.quitting = false;
        }
    }

    fn remove(&mut self, window: WindowId) {
        self.docs.remove(&window);
        if self.focused == Some(window) {
            self.focused = None;
        }
        self.note_unsaved();
        self.update_menus();
    }

    /// Is it time to end the app? While quitting, this asks about the next window with unsaved
    /// edits, until none is left.
    fn is_over(&mut self) -> bool {
        if !self.quitting {
            let empty = self.docs.is_empty() && self.start.is_none();
            return !platform::STAYS_OPEN && self.launched && empty;
        }
        let Some((window, doc)) = self.docs.iter().find(|(_, d)| d.unsaved) else {
            return true;
        };
        if !doc.asking && !doc.closing {
            self.close(*window);
        }
        false
    }

    fn note_unsaved(&self) {
        platform::note_unsaved(self.docs.values().any(|d| d.unsaved));
    }

    // -----------------------------------------------------------------------------------------
    // Menus
    // -----------------------------------------------------------------------------------------

    fn update_menus(&self) {
        let on_graph = self.focused.is_some_and(|id| self.docs.contains_key(&id));
        for item in self.menus.iter().flat_map(|m| &m.page_items) {
            item.set_enabled(on_graph);
        }
    }

    fn recent_changed(&mut self) {
        self.fill_recent_menu();
        if let Some(start) = &mut self.start {
            start.recent = self.recent.existing();
            let _ = start.view.load_html(&start::page(&start.recent));
        }
    }

    fn fill_recent_menu(&mut self) {
        let Some(menus) = &mut self.menus else { return };
        while menus.recent.remove_at(0).is_some() {}
        menus.recent_paths = self.recent.existing();
        for (i, path) in menus.recent_paths.iter().enumerate() {
            let _ = menus.recent.append(&MenuItem::with_id(
                format!("recent:{i}"),
                // A single & would mark the letter after it.
                file_name(path).replace('&', "&&"),
                true,
                None,
            ));
        }
        if !menus.recent_paths.is_empty() {
            let _ = menus.recent.append(&PredefinedMenuItem::separator());
        }
        let clear = MenuItem::with_id(
            "clear-recent",
            "Clear Menu",
            !menus.recent_paths.is_empty(),
            None,
        );
        let _ = menus.recent.append(&clear);
    }
}

struct Menus {
    /// Kept: the menu bar goes when it is dropped.
    bar: Menu,
    /// The items that need a graph in front.
    page_items: Vec<MenuItem>,
    recent: Submenu,
    recent_paths: Vec<PathBuf>,
}

impl Menus {
    fn new() -> Self {
        let mut page_items = Vec::new();
        let mut on_page = |(title, call, keys): PageItem| {
            let item = item(&format!("{}{call}", page::PAGE_ITEM), title, keys);
            item.set_enabled(false);
            page_items.push(item.clone());
            item
        };
        let recent = Submenu::new("Open Recent", true);
        let about = AboutMetadata {
            name: Some("Locust".into()),
            version: Some(env!("CARGO_PKG_VERSION").into()),
            ..Default::default()
        };
        let about = PredefinedMenuItem::about(None, Some(about));
        let line = PredefinedMenuItem::separator;
        let bar = Menu::new();

        let export = Submenu::new("Export", true);
        for entry in page::EXPORTS {
            let _ = export.append(&on_page(entry));
        }
        let file = Submenu::new("File", true);
        let _ = file.append_items(&[
            &item("new", "New…", Some("CmdOrCtrl+N")),
            &item("open", "Open…", Some("CmdOrCtrl+O")),
            &recent,
            &line(),
            &on_page(page::SAVE),
            &export,
            &line(),
        ]);
        platform::end_file_menu(&file);

        let edit = Submenu::new("Edit", true);
        let _ = edit.append_items(&[
            &on_page(page::UNDO),
            &on_page(page::REDO),
            &line(),
            &PredefinedMenuItem::cut(None),
            &PredefinedMenuItem::copy(None),
            &PredefinedMenuItem::paste(None),
            &PredefinedMenuItem::select_all(None),
        ]);

        let view = Submenu::new("View", true);
        for entry in page::CENTERS {
            let _ = view.append(&on_page(entry));
        }
        let _ = view.append(&line());
        for entry in page::VIEWS {
            let _ = view.append(&on_page(entry));
        }
        // macOS adds the full screen item itself.
        let _ = view.append_items(&[&line(), &on_page(page::RUN), &on_page(page::TERMINAL)]);

        let help = Submenu::new("Help", true);
        let _ = help.append(&item("guide", "Locust Guide", None));

        let menus: [&dyn IsMenuItem; 4] = [&file, &edit, &view, &help];
        platform::fill_bar(&bar, menus, &help, &about);
        Self {
            bar,
            page_items,
            recent,
            recent_paths: Vec::new(),
        }
    }
}

/// A menu item that arrives as [`AppEvent::Menu`] with this id.
pub fn item(id: &str, title: &str, keys: Option<&str>) -> MenuItem {
    let (title, keys) = platform::shortcut(title, keys);
    MenuItem::with_id(id, title, true, keys)
}

fn message_box(window: &Window, title: &str, text: &str) -> AsyncMessageDialog {
    // Windows shows the title in the narrow title bar, where a question is easy to miss and gets
    // cut off.
    let whole = format!("{title}\n\n{text}");
    let (title, text) = if cfg!(windows) {
        ("Locust", whole.as_str())
    } else {
        (title, text)
    };
    AsyncMessageDialog::new()
        .set_parent(window)
        .set_title(title)
        .set_description(text)
}

/// A web view that stays on its `own` page and passes on what that page says.
fn web_view(
    proxy: &EventLoopProxy<AppEvent>,
    window: WindowId,
    own: String,
) -> WebViewBuilder<'static> {
    let proxy = proxy.clone();
    let from = own.clone();
    let mut view = platform::view_builder();
    if platform::PAGE_SHORTCUTS {
        view = view.with_initialization_script(page::shortcut_script());
    }
    view.with_background_color((0x1d, 0x20, 0x24, 0xff))
        .with_navigation_handler(move |url| page::may_load(&url, &own))
        .with_ipc_handler(move |message| {
            if page::may_open(&message.uri().to_string(), &from) {
                let _ = proxy.send_event(AppEvent::Page(window, message.into_body()));
            }
        })
}

/// How large a graph's window opens: smaller on a small screen, which also has to hold the title
/// bar, the menus and the taskbar.
fn window_size(screen: Option<LogicalSize<f64>>) -> LogicalSize<f64> {
    let (width, height) = (1280.0, 820.0);
    screen.map_or(LogicalSize::new(width, height), |s| {
        LogicalSize::new(width.min(s.width * 0.9), height.min(s.height * 0.8))
    })
}

fn file_name(path: &Path) -> String {
    path.file_name()
        .unwrap_or(path.as_os_str())
        .to_string_lossy()
        .into_owned()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn windows_fit_the_screen() {
        let on = |width, height| {
            let size = window_size(Some(LogicalSize::new(width, height)));
            (size.width.round(), size.height.round())
        };
        assert_eq!(on(2560.0, 1440.0), (1280.0, 820.0));
        assert_eq!(on(1280.0, 832.0), (1152.0, 666.0));
        assert_eq!(on(1024.0, 768.0), (922.0, 614.0));
        assert_eq!(window_size(None), LogicalSize::new(1280.0, 820.0));
    }
}
