"""Tkinter application for editing ROS2 waypoint maps."""

from __future__ import annotations

import math
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
from typing import List, Optional, Tuple

import tkinter as tk
from PIL import Image, ImageTk

from ros2_waypoint_map_editor.core.document import (
    WaypointDocument,
    is_rotation_goal,
    measure,
)
from ros2_waypoint_map_editor.core.map_edit import (
    MAP_PAINT_VALUES,
    is_map_paint_mode,
    paint_disc,
)
from ros2_waypoint_map_editor.core.geometry import (
    MapTransform,
    Pose2D,
    normalize_degrees,
)
from ros2_waypoint_map_editor.core.map_io import (
    OccupancyMap,
    is_installed_package_resource,
    load_occupancy_map,
    load_optional_yaml,
    load_yaml,
    save_occupancy_image,
    save_occupancy_map_as,
    write_yaml,
)


class _ScrollableFrame(ttk.Frame):
    """A vertical scrolling container for dense control panels."""

    def __init__(self, parent, width: int):
        super().__init__(parent)
        self.canvas = tk.Canvas(self, width=width, highlightthickness=0)
        self.scrollbar = ttk.Scrollbar(
            self,
            orient=tk.VERTICAL,
            command=self.canvas.yview,
        )
        self.inner = ttk.Frame(self.canvas, padding=8)
        self.window_id = self.canvas.create_window(
            (0, 0),
            window=self.inner,
            anchor=tk.NW,
        )
        self.canvas.configure(yscrollcommand=self.scrollbar.set)
        self.canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.scrollbar.pack(side=tk.RIGHT, fill=tk.Y)

        self.inner.bind("<Configure>", self._on_inner_configure)
        self.canvas.bind("<Configure>", self._on_canvas_configure)
        self.canvas.bind("<Enter>", self._bind_wheel)
        self.canvas.bind("<Leave>", self._unbind_wheel)

    def _on_inner_configure(self, _event) -> None:
        self.canvas.configure(scrollregion=self.canvas.bbox("all"))

    def _on_canvas_configure(self, event) -> None:
        self.canvas.itemconfigure(self.window_id, width=event.width)

    def _bind_wheel(self, _event) -> None:
        self.canvas.bind_all("<MouseWheel>", self._on_mouse_wheel)
        self.canvas.bind_all("<Button-4>", self._on_mouse_wheel)
        self.canvas.bind_all("<Button-5>", self._on_mouse_wheel)

    def _unbind_wheel(self, _event) -> None:
        self.canvas.unbind_all("<MouseWheel>")
        self.canvas.unbind_all("<Button-4>")
        self.canvas.unbind_all("<Button-5>")

    def _on_mouse_wheel(self, event) -> None:
        if getattr(event, "num", None) == 4:
            delta = -3
        elif getattr(event, "num", None) == 5:
            delta = 3
        else:
            delta = -1 * int(event.delta / 120)
        self.canvas.yview_scroll(delta, "units")


class WaypointMapEditorApp:
    """Interactive waypoint map editor window."""

    def __init__(
            self, root: tk.Tk, map_path: Optional[Path] = None,
            waypoints_path: Optional[Path] = None,
            rotation_profiles_path: Optional[Path] = None):
        self.root = root
        self.map_path = map_path
        self.waypoints_path = waypoints_path
        self.rotation_profiles_path = rotation_profiles_path
        self.occupancy_map: Optional[OccupancyMap] = None
        self.transform: Optional[MapTransform] = None
        self.document = WaypointDocument()
        self.selected_name: Optional[str] = None
        self.dirty = False
        self.map_dirty = False
        self.zoom = 2.0
        self.photo = None
        self.map_image_item = None
        self.drag_start: Optional[Tuple[float, float]] = None
        self.measure_start: Optional[Tuple[float, float]] = None
        self.measure_end: Optional[Tuple[float, float]] = None
        self.diff_start: Optional[Tuple[float, float]] = None
        self.diff_end: Optional[Tuple[float, float]] = None
        self.undo_stack: List[dict] = []
        self.redo_stack: List[dict] = []
        self.map_undo_stack: List[Image.Image] = []
        self.map_redo_stack: List[Image.Image] = []
        self.max_undo_states = 80
        self.max_map_undo_states = 30
        self.map_painting = False
        self.rotation_adjusting = False

        self.name_var = tk.StringVar()
        self.waypoint_filter_var = tk.StringVar()
        self.x_var = tk.StringVar()
        self.y_var = tk.StringVar()
        self.yaw_var = tk.StringVar()
        self.frame_id_var = tk.StringVar(value="map")
        self.status_var = tk.StringVar(value="Open a map YAML to begin.")
        self.mode_var = tk.StringVar(value="edit")
        self.show_grid_var = tk.BooleanVar(value=True)
        self.snap_grid_var = tk.BooleanVar(value=False)
        self.grid_spacing_var = tk.StringVar(value="0.50")
        self.map_brush_size_var = tk.StringVar(value="0.15")
        self.station_id_var = tk.StringVar(value="1")
        self.post_process_var = tk.BooleanVar(value=True)
        self.diff_auto_next_var = tk.BooleanVar(value=True)
        self.rotation_enabled_var = tk.BooleanVar(value=False)
        self.rotation_direction_var = tk.StringVar(value="counterclockwise")
        self.rotation_angle_var = tk.StringVar(value="150.0")
        self.robot_preview_var = tk.BooleanVar(value=False)
        self.robot_size_x_var = tk.StringVar(value="0.795")
        self.robot_size_y_var = tk.StringVar(value="0.600")
        self.selection_summary_var = tk.StringVar(value="No waypoint selected")
        self.map_summary_var = tk.StringVar(value="No map loaded")
        self.paint_summary_var = tk.StringVar(value="Map edits: clean")
        self.document_summary_var = tk.StringVar(value="Waypoints: 0\nStations: 0")
        self.validation_summary_var = tk.StringVar(value="Validation not run")

        self.root.title("ROS2 Waypoint Map Editor")
        self.root.geometry("1280x780")
        self.root.minsize(900, 560)
        self._build_ui()
        self._bind_events()
        self.waypoint_filter_var.trace_add(
            "write",
            lambda *_args: self._refresh_waypoint_list(),
        )

        if self.waypoints_path and self.waypoints_path.exists():
            self._load_waypoints(self.waypoints_path, self.rotation_profiles_path)
        if self.map_path:
            self._load_map(self.map_path)
        self._update_title()

    def _build_ui(self) -> None:
        main = ttk.PanedWindow(self.root, orient=tk.HORIZONTAL)
        main.pack(fill=tk.BOTH, expand=True)

        sidebar = _ScrollableFrame(main, width=310)
        self._build_sidebar(sidebar.inner)
        main.add(sidebar, weight=0)

        canvas_area = ttk.Frame(main)
        self._build_canvas_area(canvas_area)
        main.add(canvas_area, weight=1)

        right_panel = ttk.Frame(main, padding=8)
        self._build_right_panel(right_panel)
        main.add(right_panel, weight=0)

        status = ttk.Label(
            self.root, textvariable=self.status_var, anchor=tk.W,
            relief=tk.SUNKEN,
        )
        status.pack(side=tk.BOTTOM, fill=tk.X)

    def _build_sidebar(self, parent: ttk.Frame) -> None:
        file_box = ttk.LabelFrame(parent, text="Files", padding=8)
        file_box.pack(fill=tk.X)
        for column in range(2):
            file_box.columnconfigure(column, weight=1)
        ttk.Button(file_box, text="Open Map", command=self.open_map).grid(
            row=0, column=0, sticky=tk.EW, padx=(0, 3), pady=2,
        )
        ttk.Button(
            file_box, text="Open YAML", command=self.open_waypoints,
        ).grid(row=0, column=1, sticky=tk.EW, padx=(3, 0), pady=2)
        ttk.Button(file_box, text="Save", command=self.save).grid(
            row=1, column=0, sticky=tk.EW, padx=(0, 3), pady=2,
        )
        ttk.Button(file_box, text="Save As", command=self.save_as).grid(
            row=1, column=1, sticky=tk.EW, padx=(3, 0), pady=2,
        )
        ttk.Button(file_box, text="Undo", command=self.undo).grid(
            row=2, column=0, sticky=tk.EW, padx=(0, 3), pady=2,
        )
        ttk.Button(file_box, text="Redo", command=self.redo).grid(
            row=2, column=1, sticky=tk.EW, padx=(3, 0), pady=2,
        )

        ttk.Label(parent, text="Waypoints").pack(anchor=tk.W, pady=(10, 2))
        ttk.Entry(
            parent,
            textvariable=self.waypoint_filter_var,
        ).pack(fill=tk.X, pady=(0, 4))
        list_frame = ttk.Frame(parent)
        list_frame.pack(fill=tk.BOTH, expand=True)
        self.listbox = tk.Listbox(
            list_frame, width=34, height=16, exportselection=False,
        )
        list_scroll = ttk.Scrollbar(
            list_frame, orient=tk.VERTICAL, command=self.listbox.yview,
        )
        self.listbox.configure(yscrollcommand=list_scroll.set)
        self.listbox.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        list_scroll.pack(side=tk.RIGHT, fill=tk.Y)

        form = ttk.LabelFrame(parent, text="Pose", padding=8)
        form.pack(fill=tk.X, pady=(8, 0))
        self._entry_row(form, "Name", self.name_var, 0)
        self._entry_row(form, "X", self.x_var, 1)
        self._entry_row(form, "Y", self.y_var, 2)
        self._entry_row(form, "Yaw deg", self.yaw_var, 3)
        self._entry_row(form, "Frame", self.frame_id_var, 4)
        form.columnconfigure(1, weight=1)
        pose_buttons = ttk.Frame(form)
        pose_buttons.grid(row=5, column=0, columnspan=2, sticky=tk.EW, pady=(6, 0))
        pose_buttons.columnconfigure(0, weight=1)
        pose_buttons.columnconfigure(1, weight=1)
        ttk.Button(
            pose_buttons, text="Apply", command=self.apply_fields,
        ).grid(row=0, column=0, sticky=tk.EW, padx=(0, 3), pady=2)
        ttk.Button(
            pose_buttons, text="New", command=self.new_custom_waypoint,
        ).grid(row=0, column=1, sticky=tk.EW, padx=(3, 0), pady=2)
        ttk.Button(
            pose_buttons, text="Delete", command=self.delete_selected,
        ).grid(row=1, column=0, sticky=tk.EW, padx=(0, 3), pady=2)
        ttk.Button(
            pose_buttons, text="Center", command=self.center_selected,
        ).grid(row=1, column=1, sticky=tk.EW, padx=(3, 0), pady=2)

        station_box = ttk.LabelFrame(parent, text="Station Workflow", padding=8)
        station_box.pack(fill=tk.X, pady=(8, 0))
        self._entry_row(station_box, "Station", self.station_id_var, 0)
        ttk.Checkbutton(
            station_box, text="post_process", variable=self.post_process_var,
        ).grid(row=1, column=0, columnspan=2, sticky=tk.W, pady=2)
        station_buttons = ttk.Frame(station_box)
        station_buttons.grid(row=2, column=0, columnspan=2, sticky=tk.EW, pady=(6, 0))
        station_buttons.columnconfigure(0, weight=1)
        station_buttons.columnconfigure(1, weight=1)
        ttk.Button(
            station_buttons, text="Sub Goal", command=self.select_station_sub_goal,
        ).grid(row=0, column=0, sticky=tk.EW, padx=(0, 3), pady=2)
        ttk.Button(
            station_buttons, text="Goal", command=self.select_station_goal,
        ).grid(row=0, column=1, sticky=tk.EW, padx=(3, 0), pady=2)
        ttk.Button(
            station_buttons, text="Create 1-20", command=self.create_competition_set,
        ).grid(row=1, column=0, columnspan=2, sticky=tk.EW, pady=2)
        station_box.columnconfigure(1, weight=1)

        tools = ttk.LabelFrame(parent, text="Tools", padding=8)
        tools.pack(fill=tk.X, pady=(8, 0))
        self._combo_row(
            tools,
            "Mode",
            self.mode_var,
            (
                "edit",
                "measure",
                "diff",
                "pan",
                "set rotation",
                "paint free",
                "paint occupied",
                "paint unknown",
            ),
            0,
        )
        self._combo_row(
            tools, "Grid m", self.grid_spacing_var,
            ("0.05", "0.10", "0.25", "0.50", "1.00"), 1,
        )
        self._entry_row(tools, "Brush r m", self.map_brush_size_var, 2)
        ttk.Checkbutton(
            tools, text="Show grid", variable=self.show_grid_var,
            command=self.redraw,
        ).grid(row=3, column=0, columnspan=2, sticky=tk.W, pady=2)
        ttk.Checkbutton(
            tools, text="Snap to grid", variable=self.snap_grid_var,
        ).grid(row=4, column=0, columnspan=2, sticky=tk.W, pady=2)
        ttk.Checkbutton(
            tools, text="Auto next station", variable=self.diff_auto_next_var,
        ).grid(row=5, column=0, columnspan=2, sticky=tk.W, pady=2)
        tools.columnconfigure(1, weight=1)

        rotation_box = ttk.LabelFrame(parent, text="Rotation Profile", padding=8)
        rotation_box.pack(fill=tk.X, pady=(8, 0))
        ttk.Checkbutton(
            rotation_box, text="Use rotation", variable=self.rotation_enabled_var,
        ).pack(anchor=tk.W)
        self._packed_entry(rotation_box, "Angle deg", self.rotation_angle_var)
        ttk.Label(rotation_box, text="Direction").pack(anchor=tk.W, pady=(4, 2))
        ttk.Combobox(
            rotation_box, textvariable=self.rotation_direction_var,
            values=("clockwise", "counterclockwise"), state="readonly",
        ).pack(fill=tk.X)
        rot_buttons = ttk.Frame(rotation_box)
        rot_buttons.pack(fill=tk.X, pady=(6, 0))
        rot_buttons.columnconfigure(0, weight=1)
        rot_buttons.columnconfigure(1, weight=1)
        ttk.Button(
            rot_buttons, text="Set", command=self.apply_rotation_profile,
        ).grid(row=0, column=0, sticky=tk.EW, padx=(0, 3))
        ttk.Button(
            rot_buttons, text="Remove", command=self.clear_rotation_profile,
        ).grid(row=0, column=1, sticky=tk.EW, padx=(3, 0))

        robot_box = ttk.LabelFrame(parent, text="Robot Preview", padding=8)
        robot_box.pack(fill=tk.X, pady=(8, 0))
        ttk.Checkbutton(
            robot_box, text="Show footprint", variable=self.robot_preview_var,
            command=self.redraw,
        ).pack(anchor=tk.W)
        self._packed_entry(robot_box, "Size X m", self.robot_size_x_var)
        self._packed_entry(robot_box, "Size Y m", self.robot_size_y_var)

    def _build_right_panel(self, parent: ttk.Frame) -> None:
        parent.configure(width=260)
        parent.pack_propagate(False)

        selection_box = ttk.LabelFrame(parent, text="Selection", padding=8)
        selection_box.pack(fill=tk.X)
        ttk.Label(
            selection_box,
            textvariable=self.selection_summary_var,
            justify=tk.LEFT,
            wraplength=220,
        ).pack(anchor=tk.W, fill=tk.X)
        ttk.Button(
            selection_box,
            text="Copy Pose",
            command=self.copy_selected_pose,
        ).pack(fill=tk.X, pady=(8, 0))

        map_box = ttk.LabelFrame(parent, text="Map", padding=8)
        map_box.pack(fill=tk.X, pady=(8, 0))
        ttk.Label(
            map_box,
            textvariable=self.map_summary_var,
            justify=tk.LEFT,
            wraplength=220,
        ).pack(anchor=tk.W, fill=tk.X)
        ttk.Label(
            map_box,
            textvariable=self.paint_summary_var,
            justify=tk.LEFT,
            wraplength=220,
        ).pack(anchor=tk.W, fill=tk.X, pady=(6, 0))

        map_buttons = ttk.Frame(map_box)
        map_buttons.pack(fill=tk.X, pady=(8, 0))
        map_buttons.columnconfigure(0, weight=1)
        map_buttons.columnconfigure(1, weight=1)
        ttk.Button(
            map_buttons,
            text="Save Map",
            command=self.save_map_image,
        ).grid(row=0, column=0, sticky=tk.EW, padx=(0, 3), pady=2)
        ttk.Button(
            map_buttons,
            text="Save As",
            command=self.save_map_image_as,
        ).grid(row=0, column=1, sticky=tk.EW, padx=(3, 0), pady=2)
        ttk.Button(
            map_buttons,
            text="Reload",
            command=self.reload_map_image,
        ).grid(row=1, column=0, columnspan=2, sticky=tk.EW, pady=2)

        paint_box = ttk.LabelFrame(parent, text="Paint Values", padding=8)
        paint_box.pack(fill=tk.X, pady=(8, 0))
        for label, value in (
            ("free", MAP_PAINT_VALUES["paint free"]),
            ("occupied", MAP_PAINT_VALUES["paint occupied"]),
            ("unknown", MAP_PAINT_VALUES["paint unknown"]),
        ):
            ttk.Label(paint_box, text=f"{label}: {value}").pack(anchor=tk.W)

        document_box = ttk.LabelFrame(parent, text="Document", padding=8)
        document_box.pack(fill=tk.X, pady=(8, 0))
        ttk.Label(
            document_box,
            textvariable=self.document_summary_var,
            justify=tk.LEFT,
            wraplength=220,
        ).pack(anchor=tk.W, fill=tk.X)

        validation_box = ttk.LabelFrame(parent, text="Field Check", padding=8)
        validation_box.pack(fill=tk.BOTH, expand=True, pady=(8, 0))
        ttk.Button(
            validation_box,
            text="Validate",
            command=self.run_validation,
        ).pack(fill=tk.X)
        ttk.Label(
            validation_box,
            textvariable=self.validation_summary_var,
            justify=tk.LEFT,
            wraplength=220,
        ).pack(anchor=tk.W, fill=tk.BOTH, expand=True, pady=(6, 0))

    def _build_canvas_area(self, parent: ttk.Frame) -> None:
        toolbar = ttk.Frame(parent, padding=(0, 8, 8, 4))
        toolbar.pack(fill=tk.X)
        ttk.Button(toolbar, text="-", width=3,
                   command=lambda: self.set_zoom(self.zoom / 1.25)).pack(
            side=tk.LEFT, padx=(8, 2),
        )
        ttk.Button(toolbar, text="+", width=3,
                   command=lambda: self.set_zoom(self.zoom * 1.25)).pack(
            side=tk.LEFT, padx=2,
        )
        ttk.Button(toolbar, text="Fit", command=self.fit_to_window).pack(
            side=tk.LEFT, padx=2,
        )
        ttk.Button(toolbar, text="Clear Measure", command=self.clear_measurement).pack(
            side=tk.LEFT, padx=2,
        )
        self.map_label_var = tk.StringVar(value="No map loaded")
        ttk.Label(toolbar, textvariable=self.map_label_var).pack(side=tk.LEFT, padx=(12, 0))

        canvas_frame = ttk.Frame(parent)
        canvas_frame.pack(fill=tk.BOTH, expand=True)
        self.canvas = tk.Canvas(canvas_frame, bg="#202124", highlightthickness=0)
        h_scroll = ttk.Scrollbar(
            canvas_frame, orient=tk.HORIZONTAL, command=self.canvas.xview,
        )
        v_scroll = ttk.Scrollbar(
            canvas_frame, orient=tk.VERTICAL, command=self.canvas.yview,
        )
        self.canvas.configure(xscrollcommand=h_scroll.set, yscrollcommand=v_scroll.set)
        self.canvas.grid(row=0, column=0, sticky=tk.NSEW)
        v_scroll.grid(row=0, column=1, sticky=tk.NS)
        h_scroll.grid(row=1, column=0, sticky=tk.EW)
        canvas_frame.columnconfigure(0, weight=1)
        canvas_frame.rowconfigure(0, weight=1)

    def _entry_row(self, parent: ttk.Frame, label: str,
                   variable: tk.StringVar, row: int) -> None:
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky=tk.W, pady=2)
        ttk.Entry(parent, textvariable=variable).grid(
            row=row, column=1, sticky=tk.EW, pady=2,
        )

    def _combo_row(self, parent: ttk.Frame, label: str, variable: tk.StringVar,
                   values: Tuple[str, ...], row: int) -> None:
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky=tk.W, pady=2)
        combo = ttk.Combobox(parent, textvariable=variable, values=values, width=12)
        combo.grid(row=row, column=1, sticky=tk.EW, pady=2)
        combo.bind("<<ComboboxSelected>>", lambda _event: self._on_mode_or_grid_changed())

    def _packed_entry(self, parent: ttk.Frame, label: str,
                      variable: tk.StringVar) -> None:
        row = ttk.Frame(parent)
        row.pack(fill=tk.X, pady=2)
        ttk.Label(row, text=label).pack(side=tk.LEFT)
        ttk.Entry(row, textvariable=variable, width=8).pack(side=tk.RIGHT)

    def _bind_events(self) -> None:
        self.listbox.bind("<<ListboxSelect>>", self._on_list_select)
        self.canvas.bind("<ButtonPress-1>", self._on_left_press)
        self.canvas.bind("<B1-Motion>", self._on_left_drag)
        self.canvas.bind("<ButtonRelease-1>", self._on_left_release)
        self.canvas.bind("<ButtonPress-3>", self._on_right_press)
        self.canvas.bind("<ButtonPress-2>", self._on_middle_press)
        self.canvas.bind("<B2-Motion>", self._on_middle_drag)
        self.canvas.bind("<MouseWheel>", self._on_mouse_wheel)
        self.canvas.bind("<Button-4>", self._on_mouse_wheel)
        self.canvas.bind("<Button-5>", self._on_mouse_wheel)
        self.canvas.bind("<Motion>", self._on_motion)
        self.root.bind("<Control-s>", lambda _event: self.save())
        self.root.bind("<Control-z>", lambda _event: self.undo())
        self.root.bind("<Control-y>", lambda _event: self.redo())
        self.root.bind("<Delete>", lambda _event: self.delete_selected())
        self.root.bind("<Alt-Left>", lambda _event: self.nudge_selected(-1, 0))
        self.root.bind("<Alt-Right>", lambda _event: self.nudge_selected(1, 0))
        self.root.bind("<Alt-Up>", lambda _event: self.nudge_selected(0, 1))
        self.root.bind("<Alt-Down>", lambda _event: self.nudge_selected(0, -1))
        self.root.bind("<Alt-q>", lambda _event: self.rotate_selected(5.0))
        self.root.bind("<Alt-e>", lambda _event: self.rotate_selected(-5.0))
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def open_map(self) -> None:
        if self.map_dirty and not self._confirm_discard():
            return
        chosen = filedialog.askopenfilename(
            title="Open ROS map YAML",
            filetypes=(("YAML files", "*.yaml *.yml"), ("All files", "*.*")),
        )
        if chosen:
            self._load_map(Path(chosen).expanduser().resolve())

    def open_waypoints(self) -> None:
        if self.dirty and not self._confirm_discard():
            return
        chosen = filedialog.askopenfilename(
            title="Open waypoint YAML",
            filetypes=(("YAML files", "*.yaml *.yml"), ("All files", "*.*")),
        )
        if chosen:
            path = Path(chosen).expanduser().resolve()
            rotation_path = self._default_rotation_path(path)
            self._load_waypoints(path, rotation_path)

    def _load_map(self, path: Path) -> None:
        try:
            self.occupancy_map = load_occupancy_map(path)
            self.transform = MapTransform(self.occupancy_map.metadata)
            self.map_path = path
            self.map_dirty = False
            self.map_undo_stack.clear()
            self.map_redo_stack.clear()
            self.map_painting = False
            self.map_label_var.set(f"Map: {path}")
            self._refresh_image()
            self.redraw()
            self.status_var.set(f"Loaded map {path}.")
            self._update_title()
        except Exception as exc:
            messagebox.showerror("Map load failed", str(exc))

    def _load_waypoints(
            self, path: Path, rotation_profiles_path: Optional[Path]) -> None:
        try:
            data = load_yaml(path) if path.exists() else {}
            rotation_data = load_optional_yaml(
                rotation_profiles_path, {"rotation_profiles": {}},
            )
            self.document = WaypointDocument(data, rotation_data)
            self.waypoints_path = path
            self.rotation_profiles_path = rotation_profiles_path
            self.frame_id_var.set(self.document.frame_id)
            self.selected_name = None
            self.dirty = False
            self.undo_stack.clear()
            self.redo_stack.clear()
            self._refresh_waypoint_list()
            self.redraw()
            self.status_var.set(f"Loaded waypoints {path}.")
            self._update_title()
        except Exception as exc:
            messagebox.showerror("Waypoint load failed", str(exc))

    def save_map_image(self) -> None:
        if not self.occupancy_map:
            self.status_var.set("No map image to save.")
            return
        if is_installed_package_resource(self.occupancy_map.image_path):
            messagebox.showwarning(
                "Use Save Map As",
                "Installed package map assets are read-only examples. "
                "Choose a writable project directory for the edited map.",
            )
            self.save_map_image_as()
            return
        try:
            backup_path = save_occupancy_image(self.occupancy_map)
            self.map_dirty = False
            self.map_undo_stack.clear()
            self.map_redo_stack.clear()
            self._update_title()
            self._refresh_inspector()
            if backup_path:
                self.status_var.set(
                    f"Saved map image {self.occupancy_map.image_path}; "
                    f"backup {backup_path.name}."
                )
            else:
                self.status_var.set(
                    f"Saved map image {self.occupancy_map.image_path}."
                )
        except Exception as exc:
            messagebox.showerror("Map save failed", str(exc))

    def save_map_image_as(self) -> None:
        if not self.occupancy_map:
            self.status_var.set("No map image to save.")
            return
        target_dir = filedialog.askdirectory(
            title="Save editable map copy",
            initialdir=str(self.occupancy_map.yaml_path.parent),
            mustexist=False,
        )
        if not target_dir:
            return
        try:
            yaml_path, image_path = save_occupancy_map_as(
                self.occupancy_map,
                Path(target_dir).expanduser().resolve(),
            )
            self.occupancy_map.yaml_path = yaml_path
            self.occupancy_map.image_path = image_path
            self.map_path = yaml_path
            self.map_dirty = False
            self.map_undo_stack.clear()
            self.map_redo_stack.clear()
            self.map_label_var.set(f"Map: {yaml_path}")
            self._update_title()
            self._refresh_inspector()
            self.status_var.set(
                f"Saved editable map copy: {yaml_path} -> {image_path.name}."
            )
        except Exception as exc:
            messagebox.showerror("Map save failed", str(exc))

    def reload_map_image(self) -> None:
        if not self.map_path:
            self.status_var.set("No map YAML to reload.")
            return
        if self.map_dirty and not self._confirm_discard():
            return
        self._load_map(self.map_path)

    def _refresh_image(self) -> None:
        if not self.occupancy_map:
            return
        width = max(1, int(self.occupancy_map.metadata.width * self.zoom))
        height = max(1, int(self.occupancy_map.metadata.height * self.zoom))
        resampling = getattr(Image, "Resampling", Image).NEAREST
        image = self.occupancy_map.image.resize((width, height), resampling)
        self.photo = ImageTk.PhotoImage(image)
        if self.map_image_item is None:
            self.map_image_item = self.canvas.create_image(
                0, 0, image=self.photo, anchor=tk.NW, tags=("map",),
            )
        else:
            self.canvas.itemconfigure(self.map_image_item, image=self.photo)
        self.canvas.configure(scrollregion=(0, 0, width, height))

    def redraw(self) -> None:
        self.canvas.delete("grid")
        self.canvas.delete("overlay")
        self.canvas.delete("measure")
        self.canvas.delete("diff")
        self.canvas.delete("robot")
        self.canvas.delete("rotation")
        self._refresh_inspector()
        if not self.occupancy_map or not self.transform:
            return
        self._draw_grid()
        self._draw_sequence()
        self._draw_rotation_profiles()
        self._draw_robot_preview()
        for name in self.document.ordered_names():
            self._draw_waypoint(name)
        self._draw_measurement()
        self._draw_diff_preview()

    def _refresh_inspector(self) -> None:
        if self.selected_name and self.selected_name in self.document.waypoints:
            pose = self.document.pose(self.selected_name)
            self.selection_summary_var.set(
                f"{self.selected_name}\n"
                f"x {pose.x:.3f}\n"
                f"y {pose.y:.3f}\n"
                f"yaw {normalize_degrees(math.degrees(pose.yaw)):.1f} deg"
            )
        else:
            self.selection_summary_var.set("No waypoint selected")

        if self.occupancy_map:
            metadata = self.occupancy_map.metadata
            self.map_summary_var.set(
                f"{self.occupancy_map.yaml_path.name}\n"
                f"{metadata.width} x {metadata.height} px\n"
                f"resolution {metadata.resolution:g} m/px\n"
                f"image {self.occupancy_map.image_path.name}"
            )
        else:
            self.map_summary_var.set("No map loaded")

        map_state = "dirty" if self.map_dirty else "clean"
        self.paint_summary_var.set(
            f"Map edits: {map_state}\n"
            f"mode {self.mode_var.get()}\n"
            f"brush r {self.map_brush_size_var.get()} m\n"
            f"undo {len(self.map_undo_stack)} / redo {len(self.map_redo_stack)}"
        )
        station_count = len([
            station for station in self.document.stations.values()
            if isinstance(station, dict)
        ])
        waypoint_state = "dirty" if self.dirty else "clean"
        self.document_summary_var.set(
            f"Waypoints: {len(self.document.waypoints)}\n"
            f"Sequence: {len(self.document.sequence)}\n"
            f"Stations: {station_count}\n"
            f"Waypoint edits: {waypoint_state}"
        )

    def run_validation(self) -> None:
        findings = self._validation_findings()
        if not findings:
            self.validation_summary_var.set("OK\nNo field-check issues found.")
            self.status_var.set("Validation OK.")
            return

        visible_findings = findings[:8]
        overflow = len(findings) - len(visible_findings)
        summary = [f"{len(findings)} issue(s)"]
        summary.extend(f"- {finding}" for finding in visible_findings)
        if overflow > 0:
            summary.append(f"- ... {overflow} more")
        self.validation_summary_var.set("\n".join(summary))
        self.status_var.set(f"Validation found {len(findings)} issue(s).")

    def _validation_findings(self) -> List[str]:
        findings: List[str] = []
        if not self.occupancy_map or not self.transform:
            findings.append("No map YAML loaded.")
        elif is_installed_package_resource(self.occupancy_map.image_path):
            findings.append("Map image is an installed example; use Save Map As.")

        if not self.document.waypoints:
            findings.append("No waypoints loaded.")

        missing_sequence = [
            name for name in self.document.sequence
            if name not in self.document.waypoints
        ]
        if missing_sequence:
            findings.append(
                f"Sequence has missing waypoint refs: "
                f"{', '.join(missing_sequence[:3])}."
            )

        duplicate_sequence = self._duplicates(self.document.sequence)
        if duplicate_sequence:
            findings.append(
                f"Sequence has duplicate refs: "
                f"{', '.join(duplicate_sequence[:3])}."
            )

        if self.occupancy_map and self.transform:
            metadata = self.occupancy_map.metadata
            outside = []
            for name in self.document.ordered_names():
                pose = self.document.pose(name)
                pixel_x, pixel_y = self.transform.map_to_pixel(pose.x, pose.y)
                if (
                    pixel_x < 0.0
                    or pixel_y < 0.0
                    or pixel_x >= metadata.width
                    or pixel_y >= metadata.height
                ):
                    outside.append(name)
            if outside:
                findings.append(
                    f"Waypoint outside map bounds: {', '.join(outside[:3])}."
                )

        for station_key, station in self.document.stations.items():
            if not isinstance(station, dict):
                findings.append(f"Station {station_key} is not a mapping.")
                continue
            sequence = station.get("sequence", [])
            if not isinstance(sequence, list):
                findings.append(f"Station {station_key} sequence is not a list.")
                continue
            missing = [name for name in sequence if name not in self.document.waypoints]
            if missing:
                findings.append(
                    f"Station {station_key} has missing refs: "
                    f"{', '.join(missing[:3])}."
                )
            try:
                station_id = int(station_key)
            except (TypeError, ValueError):
                continue
            sub_name = f"station_{station_id}_sub_goal"
            goal_name = f"station_{station_id}_goal"
            if sub_name in self.document.waypoints and goal_name not in self.document.waypoints:
                findings.append(f"Station {station_id} has sub_goal but no goal.")
            if goal_name in self.document.waypoints and sub_name not in self.document.waypoints:
                findings.append(f"Station {station_id} has goal but no sub_goal.")

        for name, profile in self.document.rotation_profiles.items():
            if name not in self.document.waypoints:
                findings.append(f"Rotation profile target missing: {name}.")
                continue
            if not is_rotation_goal(name):
                findings.append(f"Rotation profile target is not station_N_goal: {name}.")
            direction = str(profile.get("direction", "")).lower()
            if direction not in ("clockwise", "counterclockwise"):
                findings.append(f"Rotation direction invalid: {name}.")
            try:
                angle = float(profile.get("angle_deg", 0.0))
            except (TypeError, ValueError):
                angle = 0.0
            if angle <= 0.0 or angle > 360.0:
                findings.append(f"Rotation angle out of range: {name}.")

        if self.map_dirty:
            findings.append("Map image has unsaved edits.")
        if self.dirty:
            findings.append("Waypoint YAML has unsaved edits.")
        return findings

    @staticmethod
    def _duplicates(items: List[str]) -> List[str]:
        seen = set()
        duplicates = []
        for item in items:
            if item in seen and item not in duplicates:
                duplicates.append(item)
            seen.add(item)
        return duplicates

    def _draw_grid(self) -> None:
        if not self.show_grid_var.get():
            return
        spacing = self._grid_spacing()
        min_x, min_y, max_x, max_y = self._map_bounds()
        start_x = math.floor(min_x / spacing) * spacing
        start_y = math.floor(min_y / spacing) * spacing
        major_every = max(1, int(round(1.0 / spacing)))

        index = 0
        x = start_x
        while x <= max_x + spacing:
            color = "#3f5f6f" if index % major_every == 0 else "#2d3f48"
            x1, y1 = self.map_to_canvas(x, min_y)
            x2, y2 = self.map_to_canvas(x, max_y)
            self.canvas.create_line(x1, y1, x2, y2, fill=color, tags=("grid",))
            x += spacing
            index += 1

        index = 0
        y = start_y
        while y <= max_y + spacing:
            color = "#3f5f6f" if index % major_every == 0 else "#2d3f48"
            x1, y1 = self.map_to_canvas(min_x, y)
            x2, y2 = self.map_to_canvas(max_x, y)
            self.canvas.create_line(x1, y1, x2, y2, fill=color, tags=("grid",))
            y += spacing
            index += 1

    def _draw_sequence(self) -> None:
        points = []
        for name in self.document.sequence:
            if name in self.document.waypoints:
                pose = self.document.pose(name)
                points.append(self.map_to_canvas(pose.x, pose.y))
        for start, end in zip(points, points[1:]):
            self.canvas.create_line(
                start[0], start[1], end[0], end[1],
                fill="#2f80ed", width=2, dash=(6, 4), tags=("overlay",),
            )

    def _draw_waypoint(self, name: str) -> None:
        pose = self.document.pose(name)
        cx, cy = self.map_to_canvas(pose.x, pose.y)
        length_m = max(0.35, 20.0 / self.zoom * self.occupancy_map.metadata.resolution)
        ex, ey = self.map_to_canvas(
            pose.x + math.cos(pose.yaw) * length_m,
            pose.y + math.sin(pose.yaw) * length_m,
        )
        selected = name == self.selected_name
        fill = "#f2994a" if selected else "#27ae60"
        outline = "#ffffff" if selected else "#0b3d24"
        radius = 6 if selected else 5
        self.canvas.create_line(
            cx, cy, ex, ey, fill=fill, width=3 if selected else 2,
            arrow=tk.LAST, arrowshape=(12, 14, 5), tags=("overlay",),
        )
        self.canvas.create_oval(
            cx - radius, cy - radius, cx + radius, cy + radius,
            fill=fill, outline=outline, width=2, tags=("overlay",),
        )
        self.canvas.create_text(
            cx + 8, cy - 8, text=name, anchor=tk.SW, fill="#111111",
            font=("TkDefaultFont", 9, "bold" if selected else "normal"),
            tags=("overlay",),
        )

    def _draw_rotation_profiles(self) -> None:
        for name, profile in self.document.rotation_profiles.items():
            if not is_rotation_goal(name) or name not in self.document.waypoints:
                continue
            try:
                angle_degrees = float(profile.get("angle_deg", 0.0))
            except (TypeError, ValueError):
                continue
            direction = str(profile.get("direction", "")).lower()
            if direction not in ("clockwise", "counterclockwise") or angle_degrees <= 0.0:
                continue
            self._draw_rotation_arc(name, direction, angle_degrees)

    def _draw_rotation_arc(self, name: str, direction: str,
                           angle_degrees: float) -> None:
        pose = self.document.pose(name)
        radius = 0.45
        sign = -1.0 if direction == "clockwise" else 1.0
        steps = max(8, int(angle_degrees / 10.0))
        points = []
        for index in range(steps + 1):
            angle = pose.yaw + sign * math.radians(angle_degrees) * index / steps
            points.extend(self.map_to_canvas(
                pose.x + math.cos(angle) * radius,
                pose.y + math.sin(angle) * radius,
            ))
        color = "#d35400" if direction == "clockwise" else "#16a085"
        self.canvas.create_line(
            *points, fill=color, width=3, arrow=tk.LAST,
            smooth=True, tags=("rotation",),
        )
        label_x = pose.x + math.cos(pose.yaw) * (radius + 0.12)
        label_y = pose.y + math.sin(pose.yaw) * (radius + 0.12)
        cx, cy = self.map_to_canvas(label_x, label_y)
        label = "CW" if direction == "clockwise" else "CCW"
        self.canvas.create_text(
            cx, cy, text=f"{label} {angle_degrees:.0f} deg",
            fill=color, font=("TkDefaultFont", 9, "bold"), tags=("rotation",),
        )

    def _draw_robot_preview(self) -> None:
        if not self.robot_preview_var.get() or not self.selected_name:
            return
        if self.selected_name not in self.document.waypoints:
            return
        try:
            size_x = max(0.01, float(self.robot_size_x_var.get()))
            size_y = max(0.01, float(self.robot_size_y_var.get()))
        except ValueError:
            self.status_var.set("Robot preview ignored: size values required.")
            return
        pose = self.document.pose(self.selected_name)
        self._draw_robot_footprint(pose, size_x, size_y)

    def _draw_robot_footprint(self, pose: Pose2D, size_x: float,
                              size_y: float) -> None:
        corners = (
            (size_x / 2.0, size_y / 2.0),
            (size_x / 2.0, -size_y / 2.0),
            (-size_x / 2.0, -size_y / 2.0),
            (-size_x / 2.0, size_y / 2.0),
        )
        points = []
        for local_x, local_y in corners:
            x, y = self._local_to_map(pose, local_x, local_y)
            points.extend(self.map_to_canvas(x, y))
        self.canvas.create_polygon(
            *points, fill="", outline="#8e44ad", width=2, tags=("robot",),
        )
        cx, cy = self.map_to_canvas(pose.x, pose.y)
        fx, fy = self._local_to_map(pose, size_x / 2.0, 0.0)
        fcx, fcy = self.map_to_canvas(fx, fy)
        self.canvas.create_line(
            cx, cy, fcx, fcy, fill="#8e44ad", width=2,
            arrow=tk.LAST, tags=("robot",),
        )

    def _draw_measurement(self) -> None:
        if not self.measure_start or not self.measure_end:
            return
        diff = measure(self.measure_start, self.measure_end)
        x1, y1 = self.map_to_canvas(*diff.start)
        x2, y2 = self.map_to_canvas(*diff.end)
        self.canvas.create_line(x1, y1, x2, y2, fill="#d00000", width=3, tags=("measure",))
        self.canvas.create_text(
            (x1 + x2) / 2.0 + 10, (y1 + y2) / 2.0 - 10,
            text=(f"{diff.distance:.3f} m  dx={diff.dx:.3f}  "
                  f"dy={diff.dy:.3f}  yaw={diff.yaw_degrees:.1f} deg"),
            anchor=tk.SW, fill="#d00000",
            font=("TkDefaultFont", 10, "bold"), tags=("measure",),
        )

    def _draw_diff_preview(self) -> None:
        if not self.diff_start or not self.diff_end:
            return
        diff = measure(self.diff_start, self.diff_end)
        x1, y1 = self.map_to_canvas(*diff.start)
        x2, y2 = self.map_to_canvas(*diff.end)
        self.canvas.create_line(
            x1, y1, x2, y2, fill="#b00020", width=3,
            arrow=tk.LAST, tags=("diff",),
        )
        self.canvas.create_text(x1 + 8, y1 + 8, text="SUB", fill="#b00020", tags=("diff",))
        self.canvas.create_text(x2 + 8, y2 + 8, text="GOAL", fill="#b00020", tags=("diff",))
        self.canvas.create_text(
            (x1 + x2) / 2.0 + 10, (y1 + y2) / 2.0 - 10,
            text=f"diff {diff.distance:.3f} m  yaw={diff.yaw_degrees:.1f} deg",
            anchor=tk.SW, fill="#b00020",
            font=("TkDefaultFont", 10, "bold"), tags=("diff",),
        )

    def select_waypoint(self, name: str) -> None:
        if name not in self.document.waypoints:
            return
        self.selected_name = name
        pose = self.document.pose(name)
        self.name_var.set(name)
        self.x_var.set(f"{pose.x:.6f}")
        self.y_var.set(f"{pose.y:.6f}")
        self.yaw_var.set(f"{normalize_degrees(math.degrees(pose.yaw)):.3f}")
        self._populate_rotation_fields(name)
        self._refresh_waypoint_list()
        self.redraw()
        self.status_var.set(f"Selected {name}.")

    def apply_fields(self) -> bool:
        if not self.selected_name:
            messagebox.showinfo("No waypoint", "Select or create a waypoint first.")
            return False
        try:
            x = float(self.x_var.get())
            y = float(self.y_var.get())
            yaw = math.radians(float(self.yaw_var.get()))
        except ValueError:
            messagebox.showerror("Invalid pose", "X, Y, and yaw must be numeric.")
            return False
        new_name = self.name_var.get().strip()
        if not new_name:
            messagebox.showerror("Invalid name", "Waypoint name is required.")
            return False
        try:
            self._push_undo()
            old_name = self.selected_name
            if new_name != old_name:
                self.document.rename(old_name, new_name)
            self.document.frame_id = self.frame_id_var.get()
            self.document.upsert_pose(new_name, Pose2D(x, y, yaw))
            self.selected_name = new_name
            self._mark_dirty()
            self._refresh_waypoint_list()
            self.redraw()
            self.status_var.set(f"Applied {new_name}.")
            return True
        except Exception as exc:
            self.undo_stack.pop()
            messagebox.showerror("Apply failed", str(exc))
            return False

    def new_custom_waypoint(self) -> None:
        pose = self._default_pose()
        name = self.document.next_custom_name(self.name_var.get() or "waypoint")
        self._push_undo()
        self.document.upsert_pose(name, pose)
        self.selected_name = name
        self._mark_dirty()
        self.select_waypoint(name)

    def select_station_sub_goal(self) -> None:
        self._create_or_select_station_waypoint("sub_goal")

    def select_station_goal(self) -> None:
        self._create_or_select_station_waypoint("goal")

    def _create_or_select_station_waypoint(self, kind: str) -> None:
        station_id = self._station_id()
        if station_id is None:
            return
        suffix = "sub_goal" if kind == "sub_goal" else "goal"
        name = f"station_{station_id}_{suffix}"
        if name not in self.document.waypoints:
            self._push_undo()
            self.document.upsert_pose(name, self._default_pose())
            self.document.ensure_station_membership(
                name, post_process=self.post_process_var.get(),
            )
            self._mark_dirty()
        self.select_waypoint(name)

    def create_competition_set(self) -> None:
        if not self._has_map():
            return
        self._push_undo()
        created = self.document.create_competition_set(
            self._default_pose(), post_process=self.post_process_var.get(),
        )
        self.selected_name = "station_1_sub_goal"
        self._mark_dirty()
        self.select_waypoint(self.selected_name)
        self.status_var.set(f"Competition set ready: {created} new waypoints.")

    def delete_selected(self) -> None:
        if not self.selected_name:
            return
        name = self.selected_name
        if not messagebox.askyesno("Delete waypoint", f"Delete {name}?"):
            return
        self._push_undo()
        self.document.delete(name)
        self.selected_name = None
        self.name_var.set("")
        self.x_var.set("")
        self.y_var.set("")
        self.yaw_var.set("")
        self._mark_dirty()
        self._refresh_waypoint_list()
        self.redraw()
        self.status_var.set(f"Deleted {name}.")

    def apply_rotation_profile(self) -> None:
        if not self.selected_name:
            return
        if not self.rotation_enabled_var.get():
            self.clear_rotation_profile()
            return
        try:
            angle_degrees = float(self.rotation_angle_var.get())
            self._push_undo()
            self.document.set_rotation_profile(
                self.selected_name,
                self.rotation_direction_var.get(),
                angle_degrees,
            )
            self._mark_dirty()
            self.redraw()
            self.status_var.set(f"Rotation profile set for {self.selected_name}.")
        except Exception as exc:
            if self.undo_stack:
                self.undo_stack.pop()
            messagebox.showerror("Rotation failed", str(exc))

    def clear_rotation_profile(self) -> None:
        if not self.selected_name:
            return
        self._push_undo()
        self.document.clear_rotation_profile(self.selected_name)
        self.rotation_enabled_var.set(False)
        self._mark_dirty()
        self.redraw()
        self.status_var.set(f"Rotation profile removed for {self.selected_name}.")

    def save_as(self) -> None:
        chosen = filedialog.asksaveasfilename(
            title="Save waypoint YAML",
            initialdir=str(self.waypoints_path.parent) if self.waypoints_path else ".",
            initialfile=self.waypoints_path.name if self.waypoints_path else "waypoints.yaml",
            defaultextension=".yaml",
            filetypes=(("YAML files", "*.yaml"), ("All files", "*.*")),
        )
        if chosen:
            self.waypoints_path = Path(chosen).expanduser().resolve()
            self.rotation_profiles_path = self._default_rotation_path(self.waypoints_path)
            self.save()

    def save(self) -> None:
        if not self.waypoints_path:
            self.save_as()
            return
        if self.selected_name and not self.apply_fields():
            return
        write_yaml(self.waypoints_path, self.document.normalized_waypoints())
        if self.rotation_profiles_path:
            write_yaml(
                self.rotation_profiles_path,
                self.document.normalized_rotation_profiles(),
            )
        self.document = WaypointDocument(
            self.document.normalized_waypoints(),
            self.document.normalized_rotation_profiles(),
        )
        self.dirty = False
        self.redo_stack.clear()
        self._refresh_waypoint_list()
        self.redraw()
        self._update_title()
        self.status_var.set(f"Saved {self.waypoints_path}.")

    def undo(self) -> None:
        if self._should_undo_map():
            self._undo_map_image()
            return
        if not self.undo_stack:
            self.status_var.set("Nothing to undo.")
            return
        self.redo_stack.append(self._snapshot())
        self._restore(self.undo_stack.pop())
        self._mark_dirty()
        self.status_var.set("Undo.")

    def redo(self) -> None:
        if self._should_redo_map():
            self._redo_map_image()
            return
        if not self.redo_stack:
            self.status_var.set("Nothing to redo.")
            return
        self.undo_stack.append(self._snapshot())
        self._restore(self.redo_stack.pop())
        self._mark_dirty()
        self.status_var.set("Redo.")

    def set_zoom(self, zoom: float) -> None:
        self.zoom = min(20.0, max(0.2, zoom))
        self._refresh_image()
        self.redraw()

    def fit_to_window(self) -> None:
        if not self.occupancy_map:
            return
        self.root.update_idletasks()
        canvas_width = max(1, self.canvas.winfo_width())
        canvas_height = max(1, self.canvas.winfo_height())
        metadata = self.occupancy_map.metadata
        self.set_zoom(min(canvas_width / metadata.width, canvas_height / metadata.height))

    def clear_measurement(self) -> None:
        self.measure_start = None
        self.measure_end = None
        self.diff_start = None
        self.diff_end = None
        self.redraw()
        self.status_var.set("Measurement cleared.")

    def center_selected(self) -> None:
        if not self.selected_name or self.selected_name not in self.document.waypoints:
            return
        pose = self.document.pose(self.selected_name)
        canvas_x, canvas_y = self.map_to_canvas(pose.x, pose.y)
        scrollregion = self.canvas.cget("scrollregion")
        if not scrollregion:
            return
        _left, _top, right, bottom = [float(value) for value in scrollregion.split()]
        view_width = max(1, self.canvas.winfo_width())
        view_height = max(1, self.canvas.winfo_height())
        self.canvas.xview_moveto(self._clamp((canvas_x - view_width / 2.0) / right))
        self.canvas.yview_moveto(self._clamp((canvas_y - view_height / 2.0) / bottom))

    def copy_selected_pose(self) -> None:
        if not self.selected_name or self.selected_name not in self.document.waypoints:
            self.status_var.set("No selected waypoint pose to copy.")
            return
        pose = self.document.pose(self.selected_name)
        text = (
            f"{self.selected_name}: "
            f"x={pose.x:.6f}, "
            f"y={pose.y:.6f}, "
            f"yaw_deg={normalize_degrees(math.degrees(pose.yaw)):.3f}"
        )
        self.root.clipboard_clear()
        self.root.clipboard_append(text)
        self.status_var.set(f"Copied pose for {self.selected_name}.")

    def nudge_selected(self, x_dir: int, y_dir: int) -> None:
        if not self.selected_name or self.selected_name not in self.document.waypoints:
            return
        step = self._grid_spacing() if self.snap_grid_var.get() else 0.05
        pose = self.document.pose(self.selected_name)
        self._push_undo()
        self.document.upsert_pose(
            self.selected_name,
            Pose2D(pose.x + x_dir * step, pose.y + y_dir * step, pose.yaw),
        )
        self._sync_fields()
        self._mark_dirty()
        self.redraw()

    def rotate_selected(self, delta_degrees: float) -> None:
        if not self.selected_name or self.selected_name not in self.document.waypoints:
            return
        pose = self.document.pose(self.selected_name)
        self._push_undo()
        self.document.upsert_pose(
            self.selected_name,
            Pose2D(pose.x, pose.y, pose.yaw + math.radians(delta_degrees)),
        )
        self._sync_fields()
        self._mark_dirty()
        self.redraw()

    def map_to_canvas(self, x: float, y: float) -> Tuple[float, float]:
        pixel_x, pixel_y = self.transform.map_to_pixel(x, y)
        return pixel_x * self.zoom, pixel_y * self.zoom

    def canvas_to_map(self, canvas_x: float, canvas_y: float) -> Tuple[float, float]:
        return self.transform.pixel_to_map(canvas_x / self.zoom, canvas_y / self.zoom)

    def _on_list_select(self, _event=None) -> None:
        selection = self.listbox.curselection()
        if selection:
            self.select_waypoint(self.listbox.get(selection[0]))

    def _on_left_press(self, event) -> None:
        if not self._has_map():
            return
        mode = self.mode_var.get()
        if mode == "pan":
            self.canvas.scan_mark(event.x, event.y)
            return
        if mode == "set rotation":
            self._start_rotation_adjust(event)
            return
        if is_map_paint_mode(mode):
            self._push_map_undo()
            self.map_painting = True
            self._paint_map_at(event)
            return
        if mode == "measure":
            self.measure_start = self._event_to_map(event)
            self.measure_end = self.measure_start
            self.redraw()
            return
        if mode == "diff":
            self.diff_start = self._event_to_map(event, snap=True)
            self.diff_end = self.diff_start
            self.redraw()
            return
        name = self._ensure_selected_for_canvas()
        if not name:
            return
        x, y = self._event_to_map(event, snap=True)
        pose = self.document.pose(name)
        self._push_undo()
        self.document.upsert_pose(name, Pose2D(x, y, pose.yaw))
        self.drag_start = (x, y)
        self._sync_fields()
        self._mark_dirty()
        self.redraw()

    def _on_left_drag(self, event) -> None:
        if not self._has_map():
            return
        mode = self.mode_var.get()
        if mode == "pan":
            self.canvas.scan_dragto(event.x, event.y, gain=1)
            return
        if mode == "set rotation" and self.rotation_adjusting:
            self._update_rotation_from_mouse(event)
            return
        if is_map_paint_mode(mode) and self.map_painting:
            self._paint_map_at(event)
            return
        if mode == "measure" and self.measure_start:
            self.measure_end = self._event_to_map(event)
            self.redraw()
            return
        if mode == "diff" and self.diff_start:
            self.diff_end = self._event_to_map(event, snap=True)
            self.redraw()
            return
        if not self.selected_name or not self.drag_start:
            return
        end_x, end_y = self._event_to_map(event)
        start_x, start_y = self.drag_start
        if math.hypot(end_x - start_x, end_y - start_y) < 0.03:
            return
        yaw = math.atan2(end_y - start_y, end_x - start_x)
        self.document.upsert_pose(self.selected_name, Pose2D(start_x, start_y, yaw))
        self._sync_fields()
        self._mark_dirty()
        self.redraw()

    def _on_left_release(self, event) -> None:
        mode = self.mode_var.get()
        if is_map_paint_mode(mode):
            if self.map_painting:
                self._paint_map_at(event)
            self.map_painting = False
        elif mode == "set rotation":
            if self.rotation_adjusting:
                self._update_rotation_from_mouse(event)
            self.rotation_adjusting = False
        elif mode == "diff" and self.diff_start:
            self.diff_end = self._event_to_map(event, snap=True)
            self._commit_diff_pair()
        elif mode == "measure" and self.measure_start:
            self.measure_end = self._event_to_map(event)
            self.redraw()
        self.drag_start = None

    def _on_right_press(self, event) -> None:
        if not self._has_map():
            return
        x, y = self._event_to_map(event)
        nearest = self._nearest_waypoint(x, y)
        if nearest:
            self.select_waypoint(nearest)

    def _on_middle_press(self, event) -> None:
        self.canvas.scan_mark(event.x, event.y)

    def _on_middle_drag(self, event) -> None:
        self.canvas.scan_dragto(event.x, event.y, gain=1)

    def _on_mouse_wheel(self, event) -> None:
        if not self._has_map():
            return
        factor = 1.0 / 1.2 if getattr(event, "num", None) == 5 or getattr(event, "delta", 0) < 0 else 1.2
        map_x, map_y = self.canvas_to_map(self.canvas.canvasx(event.x), self.canvas.canvasy(event.y))
        self.set_zoom(self.zoom * factor)
        canvas_x, canvas_y = self.map_to_canvas(map_x, map_y)
        width = max(1.0, self.occupancy_map.metadata.width * self.zoom)
        height = max(1.0, self.occupancy_map.metadata.height * self.zoom)
        self.canvas.xview_moveto(self._clamp((canvas_x - event.x) / width))
        self.canvas.yview_moveto(self._clamp((canvas_y - event.y) / height))

    def _on_motion(self, event) -> None:
        if not self._has_map():
            return
        x, y = self._event_to_map(event)
        if self.snap_grid_var.get():
            sx, sy = self._snap_to_grid(x, y)
            position = f"x={x:.3f}, y={y:.3f} | snap x={sx:.3f}, y={sy:.3f}"
        else:
            position = f"x={x:.3f}, y={y:.3f}"
        self.status_var.set(f"{position} | mode={self.mode_var.get()} | zoom={self.zoom:.2f}x")

    def _on_mode_or_grid_changed(self) -> None:
        if self.mode_var.get() == "pan":
            cursor = "fleur"
        elif self.mode_var.get() == "set rotation" or is_map_paint_mode(
                self.mode_var.get()):
            cursor = "crosshair"
        else:
            cursor = ""
        self.canvas.configure(cursor=cursor)
        self.redraw()

    def _start_rotation_adjust(self, event) -> None:
        name = self.selected_name
        if not is_rotation_goal(name) or name not in self.document.waypoints:
            nearest = self._nearest_waypoint(*self._event_to_map(event))
            if is_rotation_goal(nearest):
                self.select_waypoint(nearest)
                name = nearest
        if not is_rotation_goal(name) or name not in self.document.waypoints:
            self.status_var.set("Select a station_N_goal before set rotation.")
            self.rotation_adjusting = False
            return
        self._push_undo()
        self.rotation_adjusting = True
        self._update_rotation_from_mouse(event)

    def _update_rotation_from_mouse(self, event) -> None:
        name = self.selected_name
        if not is_rotation_goal(name) or name not in self.document.waypoints:
            return
        pose = self.document.pose(name)
        mouse_x, mouse_y = self._event_to_map(event)
        dx = mouse_x - pose.x
        dy = mouse_y - pose.y
        if math.hypot(dx, dy) < 0.03:
            return
        target_yaw = math.atan2(dy, dx)
        delta_degrees = normalize_degrees(math.degrees(target_yaw - pose.yaw))
        direction = "counterclockwise" if delta_degrees >= 0.0 else "clockwise"
        angle_degrees = abs(delta_degrees)
        if angle_degrees < 0.1:
            self.status_var.set("Rotation ignored: drag angle is too small.")
            return
        self.document.set_rotation_profile(name, direction, angle_degrees)
        self.rotation_enabled_var.set(True)
        self.rotation_direction_var.set(direction)
        self.rotation_angle_var.set(f"{angle_degrees:.1f}")
        self._mark_dirty()
        self.redraw()
        self.status_var.set(
            f"Rotation {name}: {direction}, {angle_degrees:.1f} deg."
        )

    def _paint_map_at(self, event) -> None:
        if not self.occupancy_map:
            return
        mode = self.mode_var.get()
        value = MAP_PAINT_VALUES[mode]
        pixel_x = self.canvas.canvasx(event.x) / self.zoom
        pixel_y = self.canvas.canvasy(event.y) / self.zoom
        radius_pixels = self._brush_radius_pixels()
        changed = paint_disc(
            self.occupancy_map.image,
            (pixel_x, pixel_y),
            radius_pixels,
            value,
        )
        if changed:
            self.map_dirty = True
            self._refresh_image()
            self.redraw()
            self._update_title()
            self.status_var.set(
                f"{mode}: changed {changed} pixels at "
                f"({pixel_x:.0f}, {pixel_y:.0f})."
            )

    def _brush_radius_pixels(self) -> int:
        if not self.occupancy_map:
            return 1
        try:
            radius_m = max(0.0, float(self.map_brush_size_var.get()))
        except ValueError:
            radius_m = 0.15
        return max(0, int(round(radius_m / self.occupancy_map.metadata.resolution)))

    def _push_map_undo(self) -> None:
        if not self.occupancy_map:
            return
        self.map_undo_stack.append(self.occupancy_map.image.copy())
        if len(self.map_undo_stack) > self.max_map_undo_states:
            self.map_undo_stack.pop(0)
        self.map_redo_stack.clear()

    def _undo_map_image(self) -> None:
        if not self.occupancy_map or not self.map_undo_stack:
            self.status_var.set("Nothing to undo.")
            return
        self.map_redo_stack.append(self.occupancy_map.image.copy())
        self.occupancy_map.image = self.map_undo_stack.pop()
        self.map_dirty = True
        self._refresh_image()
        self.redraw()
        self._update_title()
        self.status_var.set("Map image undo.")

    def _redo_map_image(self) -> None:
        if not self.occupancy_map or not self.map_redo_stack:
            self.status_var.set("Nothing to redo.")
            return
        self.map_undo_stack.append(self.occupancy_map.image.copy())
        self.occupancy_map.image = self.map_redo_stack.pop()
        self.map_dirty = True
        self._refresh_image()
        self.redraw()
        self._update_title()
        self.status_var.set("Map image redo.")

    def _should_undo_map(self) -> bool:
        return bool(
            self.map_undo_stack
            and (is_map_paint_mode(self.mode_var.get()) or not self.undo_stack)
        )

    def _should_redo_map(self) -> bool:
        return bool(
            self.map_redo_stack
            and (is_map_paint_mode(self.mode_var.get()) or not self.redo_stack)
        )

    def _commit_diff_pair(self) -> None:
        if not self.diff_start or not self.diff_end:
            return
        station_id = self._station_id()
        if station_id is None:
            return
        try:
            self._push_undo()
            _sub_name, goal_name = self.document.create_diff_pair(
                station_id,
                self.diff_start,
                self.diff_end,
                post_process=self.post_process_var.get(),
            )
            self.diff_start = None
            self.diff_end = None
            self.selected_name = goal_name
            self._mark_dirty()
            self.select_waypoint(goal_name)
            if self.diff_auto_next_var.get():
                self.station_id_var.set(str(min(999, station_id + 1)))
        except Exception as exc:
            if self.undo_stack:
                self.undo_stack.pop()
            messagebox.showerror("Diff pair failed", str(exc))

    def _event_to_map(self, event, snap: bool = False) -> Tuple[float, float]:
        x, y = self.canvas_to_map(self.canvas.canvasx(event.x), self.canvas.canvasy(event.y))
        return self._snap_to_grid(x, y) if snap and self.snap_grid_var.get() else (x, y)

    def _snap_to_grid(self, x: float, y: float) -> Tuple[float, float]:
        spacing = self._grid_spacing()
        return round(x / spacing) * spacing, round(y / spacing) * spacing

    def _grid_spacing(self) -> float:
        try:
            return max(0.01, float(self.grid_spacing_var.get()))
        except ValueError:
            return 0.5

    def _map_bounds(self) -> Tuple[float, float, float, float]:
        metadata = self.occupancy_map.metadata
        corners = (
            self.transform.pixel_to_map(0.0, 0.0),
            self.transform.pixel_to_map(float(metadata.width), 0.0),
            self.transform.pixel_to_map(float(metadata.width), float(metadata.height)),
            self.transform.pixel_to_map(0.0, float(metadata.height)),
        )
        xs = [point[0] for point in corners]
        ys = [point[1] for point in corners]
        return min(xs), min(ys), max(xs), max(ys)

    def _nearest_waypoint(self, x: float, y: float) -> Optional[str]:
        best_name = None
        best_distance = float("inf")
        for name in self.document.ordered_names():
            pose = self.document.pose(name)
            distance = math.hypot(pose.x - x, pose.y - y)
            if distance < best_distance:
                best_name = name
                best_distance = distance
        threshold = 14.0 / self.zoom * self.occupancy_map.metadata.resolution
        return best_name if best_distance <= threshold else None

    def _refresh_waypoint_list(self) -> None:
        selected = self.selected_name
        names = self._filtered_waypoint_names()
        self.listbox.delete(0, tk.END)
        for name in names:
            self.listbox.insert(tk.END, name)
        if selected in names:
            index = names.index(selected)
            self.listbox.selection_clear(0, tk.END)
            self.listbox.selection_set(index)
            self.listbox.see(index)

    def _filtered_waypoint_names(self) -> List[str]:
        names = self.document.ordered_names()
        query = self.waypoint_filter_var.get().strip().lower()
        if not query:
            return names
        return [name for name in names if query in name.lower()]

    def _populate_rotation_fields(self, name: str) -> None:
        profile = self.document.rotation_profiles.get(name, {})
        self.rotation_enabled_var.set(is_rotation_goal(name) and bool(profile))
        self.rotation_direction_var.set(str(profile.get("direction", "counterclockwise")).lower())
        self.rotation_angle_var.set(str(profile.get("angle_deg", 150.0)))

    def _ensure_selected_for_canvas(self) -> Optional[str]:
        if self.selected_name in self.document.waypoints:
            return self.selected_name
        self.new_custom_waypoint()
        return self.selected_name

    def _sync_fields(self) -> None:
        if self.selected_name and self.selected_name in self.document.waypoints:
            pose = self.document.pose(self.selected_name)
            self.name_var.set(self.selected_name)
            self.x_var.set(f"{pose.x:.6f}")
            self.y_var.set(f"{pose.y:.6f}")
            self.yaw_var.set(f"{normalize_degrees(math.degrees(pose.yaw)):.3f}")

    def _default_pose(self) -> Pose2D:
        if self.occupancy_map and self.transform:
            center_x, center_y = self.transform.pixel_to_map(
                self.occupancy_map.metadata.width / 2.0,
                self.occupancy_map.metadata.height / 2.0,
            )
            return Pose2D(center_x, center_y, 0.0)
        return Pose2D(0.0, 0.0, 0.0)

    def _station_id(self) -> Optional[int]:
        try:
            station_id = int(self.station_id_var.get())
        except ValueError:
            messagebox.showerror("Invalid station", "Station must be an integer.")
            return None
        if station_id <= 0:
            messagebox.showerror("Invalid station", "Station must be positive.")
            return None
        return station_id

    def _snapshot(self) -> dict:
        return {
            "document": self.document.clone(),
            "selected_name": self.selected_name,
            "frame_id": self.frame_id_var.get(),
            "station_id": self.station_id_var.get(),
            "post_process": self.post_process_var.get(),
        }

    def _restore(self, snapshot: dict) -> None:
        self.document = snapshot["document"].clone()
        self.selected_name = snapshot.get("selected_name")
        self.frame_id_var.set(snapshot.get("frame_id", self.document.frame_id))
        self.station_id_var.set(snapshot.get("station_id", "1"))
        self.post_process_var.set(bool(snapshot.get("post_process", True)))
        self.measure_start = None
        self.measure_end = None
        self.diff_start = None
        self.diff_end = None
        self._refresh_waypoint_list()
        self._sync_fields()
        self.redraw()

    def _push_undo(self) -> None:
        self.undo_stack.append(self._snapshot())
        if len(self.undo_stack) > self.max_undo_states:
            self.undo_stack.pop(0)
        self.redo_stack.clear()

    def _mark_dirty(self) -> None:
        self.dirty = True
        self._update_title()

    def _update_title(self) -> None:
        dirty = "*" if self.dirty or self.map_dirty else ""
        target = str(self.waypoints_path) if self.waypoints_path else "unsaved"
        map_mark = " map*" if self.map_dirty else ""
        self.root.title(f"ROS2 Waypoint Map Editor{dirty}{map_mark} - {target}")

    def _has_map(self) -> bool:
        if self.occupancy_map and self.transform:
            return True
        self.status_var.set("Open a ROS map YAML first.")
        return False

    def _confirm_discard(self) -> bool:
        return messagebox.askyesno(
            "Discard changes",
            "Discard unsaved waypoint or map-image changes?",
        )

    def _on_close(self) -> None:
        if (self.dirty or self.map_dirty) and not self._confirm_discard():
            return
        self.root.destroy()

    def _default_rotation_path(self, waypoints_path: Path) -> Path:
        return waypoints_path.with_name(f"{waypoints_path.stem}_rotation_profiles.yaml")

    def _local_to_map(self, pose: Pose2D, local_x: float,
                      local_y: float) -> Tuple[float, float]:
        cos_yaw = math.cos(pose.yaw)
        sin_yaw = math.sin(pose.yaw)
        return (
            pose.x + cos_yaw * local_x - sin_yaw * local_y,
            pose.y + sin_yaw * local_x + cos_yaw * local_y,
        )

    @staticmethod
    def _clamp(value: float) -> float:
        return max(0.0, min(1.0, value))
