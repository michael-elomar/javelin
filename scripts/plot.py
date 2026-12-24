"""Interactive Javelin telemetry viewer.

Requires GTK 3, PyGObject with Cairo support, and Matplotlib.
On Debian/Ubuntu with python3-gi, python3-gi-cairo and gir1.2-gtk-3.0:
    python3 -m venv --system-site-packages scripts/.venv
    scripts/.venv/bin/python -m pip install matplotlib
    scripts/.venv/bin/python scripts/plot.py [path/to/log.bin]
"""

import argparse
from array import array
from collections import defaultdict
from pathlib import Path
from struct import Struct

import gi

gi.require_version("Gtk", "3.0")
from gi.repository import Gtk
from matplotlib.backends.backend_gtk3 import NavigationToolbar2GTK3
from matplotlib.backends.backend_gtk3agg import FigureCanvasGTK3Agg
from matplotlib.colors import to_hex
from matplotlib.figure import Figure

# logger.cpp writes native-endian scalars separately, without padding.
HEADER = Struct("=QB")
VALUE = Struct("=d")


def read_log_file(path):
    """Map field names to arrays of elapsed seconds and double values."""
    fields = defaultdict(lambda: (array("d"), array("d")))
    origin = None
    with open(path, "rb") as stream:
        while header := stream.read(HEADER.size):
            if len(header) != HEADER.size:
                raise ValueError("Incomplete telemetry header at end of file.")
            timestamp, length = HEADER.unpack(header)
            name = stream.read(length)
            data = stream.read(VALUE.size)
            if len(data) != VALUE.size:
                raise ValueError("Incomplete telemetry record at end of file.")
            if origin is None:
                origin = timestamp
            times, values = fields[name.decode("utf-8")]
            times.append((timestamp - origin) / 1_000_000)
            values.append(VALUE.unpack(data)[0])
    if not fields:
        raise ValueError("The log contains no telemetry records.")
    return dict(fields)


class Viewer(Gtk.Window):
    def __init__(self):
        super().__init__(title="Javelin Telemetry")
        self.set_default_size(1200, 760)
        self.fields = {}
        self.lines = {}

        header = Gtk.HeaderBar(title="Javelin Telemetry", show_close_button=True)
        self.set_titlebar(header)
        open_button = Gtk.Button(label="Open log…")
        open_button.connect("clicked", self.choose_log)
        header.pack_start(open_button)
        self.clear = Gtk.Button(label="Clear plot")
        self.clear.connect("clicked", self.clear_plot)
        header.pack_end(self.clear)

        panes = Gtk.Paned(orientation=Gtk.Orientation.HORIZONTAL)
        self.add(panes)
        sidebar = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=10, margin=12)
        panes.pack1(sidebar, resize=False, shrink=False)
        panes.set_position(300)
        self.count = Gtk.Label(xalign=0)
        sidebar.pack_start(self.count, False, False, 0)
        self.search = Gtk.SearchEntry(placeholder_text="Filter fields")
        self.search.connect("search-changed", self.refresh_list)
        sidebar.pack_start(self.search, False, False, 0)

        self.rows = Gtk.ListStore(str, str, str)
        self.tree = Gtk.TreeView(model=self.rows, headers_visible=False)
        self.tree.append_column(
            Gtk.TreeViewColumn("Active", Gtk.CellRendererText(), text=0, foreground=1)
        )
        self.tree.append_column(
            Gtk.TreeViewColumn("Field", Gtk.CellRendererText(ypad=5), text=2)
        )
        self.tree.connect("row-activated", self.toggle_field)
        scroll = Gtk.ScrolledWindow()
        scroll.add(self.tree)
        sidebar.pack_start(scroll, True, True, 0)
        sidebar.pack_start(
            Gtk.Label(label="Double-click to show or hide a field."), False, False, 0
        )

        chart = Gtk.Box(orientation=Gtk.Orientation.VERTICAL)
        panes.pack2(chart, resize=True, shrink=False)
        figure = Figure(figsize=(5, 4), constrained_layout=True)
        self.axes = figure.subplots()
        self.canvas = FigureCanvasGTK3Agg(figure)
        self.toolbar = NavigationToolbar2GTK3(self.canvas)
        chart.pack_start(self.canvas, True, True, 0)
        chart.pack_start(self.toolbar, False, False, 0)
        self.clear_plot()

    def choose_log(self, button):
        dialog = Gtk.FileChooserDialog(
            title="Open telemetry log",
            transient_for=self,
            action=Gtk.FileChooserAction.OPEN,
        )
        dialog.add_buttons(
            "Cancel", Gtk.ResponseType.CANCEL, "Open", Gtk.ResponseType.OK
        )
        path = dialog.get_filename() if dialog.run() == Gtk.ResponseType.OK else None
        dialog.destroy()
        if path:
            self.load(Path(path))

    def load(self, path):
        try:
            self.fields = read_log_file(path)
        except (OSError, ValueError) as error:
            dialog = Gtk.MessageDialog(
                transient_for=self,
                modal=True,
                message_type=Gtk.MessageType.ERROR,
                buttons=Gtk.ButtonsType.CLOSE,
                text=f"Cannot open {path.name}",
            )
            dialog.format_secondary_text(str(error))
            dialog.run()
            dialog.destroy()
            return
        self.get_titlebar().set_subtitle(str(path))
        self.search.set_text("")
        self.clear_plot()

    def refresh_list(self, *_):
        query = self.search.get_text().casefold()
        self.rows.clear()
        for name in sorted(self.fields):
            if query in name.casefold():
                line = self.lines.get(name)
                self.rows.append(
                    (
                        "●" if line else "",
                        to_hex(line.get_color()) if line else None,
                        name,
                    )
                )

    def toggle_field(self, tree, path, column):
        row = self.rows[path]
        name = row[2]
        if name in self.lines:
            self.lines.pop(name).remove()
            row[0] = ""
        else:
            times, values = self.fields[name]
            (line,) = self.axes.plot(
                times, values, linewidth=1.6, marker="o" if len(times) == 1 else None
            )
            self.lines[name] = line
            row[0], row[1] = "●", to_hex(line.get_color())
        self.redraw()

    def clear_plot(self, *_):
        self.lines.clear()
        self.axes.clear()
        self.axes.set_xlabel("Elapsed time (s)")
        self.axes.set_ylabel("Value")
        self.axes.grid(color="#e1e6ed")
        self.axes.margins(x=0.02)
        self.hint = self.axes.text(
            0.5,
            0.5,
            "Double-click a field to plot it"
            if self.fields
            else "Open a telemetry log",
            transform=self.axes.transAxes,
            ha="center",
            color="#50647a",
            fontsize=14,
        )
        self.refresh_list()
        self.redraw()

    def redraw(self):
        self.count.set_markup(
            f"<b>Fields ({len(self.fields)})</b>   ·   {len(self.lines)} plotted"
        )
        self.clear.set_sensitive(bool(self.lines))
        self.hint.set_visible(not self.lines)
        if self.lines:
            self.axes.set_axis_on()
            self.axes.relim()
            self.axes.autoscale()
            self.axes.legend(
                list(self.lines.values()), list(self.lines), loc="upper right"
            )
        else:
            self.axes.set_axis_off()
            if self.axes.get_legend():
                self.axes.get_legend().remove()
        self.toolbar.update()
        self.canvas.draw_idle()


def main():
    parser = argparse.ArgumentParser(description="Explore Javelin telemetry")
    parser.add_argument("log", nargs="?", type=Path, help="Defaults to ~/log.bin")
    args = parser.parse_args()
    viewer = Viewer()
    viewer.connect("destroy", Gtk.main_quit)
    viewer.show_all()
    path = args.log or Path.home() / "log.bin"
    if args.log or path.exists():
        viewer.load(path.expanduser())
    Gtk.main()


if __name__ == "__main__":
    main()
