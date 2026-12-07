# MIT License
# 
# Copyright (c) 2024 <COPYRIGHT_HOLDERS>
# 
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
# 
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
# 
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.
# 

"""
Omniverse UI Framework:
  https://docs.omniverse.nvidia.com/kit/docs/omni.ui/latest/Overview.html

Isaac Sim UI Utilities extension:
  https://docs.omniverse.nvidia.com/py/isaacsim/source/extensions/omni.isaac.ui/docs/index.html
"""

import omni.kit.ui
import omni.ui as ui


class UIBuilder:
    """Manage extension UI"""

    def __init__(self, window_title, menu_path=None, on_update_macs=None):
        self._menu = None
        self._window = None
        self._table_frame = None
        self._on_update_macs = on_update_macs   # called with {device prim path: typed MAC} for edited rows
        self._mac_models = {}                   # {device prim path: model of that row's MAC field}
        self._menu_path = menu_path
        self._window_title = window_title
        
        # create menu
        if self._menu_path:
            self._menu = omni.kit.ui.get_editor_menu().add_item(self._menu_path, self.on_toggle, toggle=True, value=False)

        self.robots_data = {}

    def on_toggle(self, *args, **kwargs):
        """Toggle window visibility"""
        self.build_ui()
        if self._window is not None:
            self._window.visible = not self._window.visible

    def build_ui(self):
        """Build the Graphical User Interface (GUI) in the underlying windowing system"""
        if not self._window:
            self._window = ui.Window(title=self._window_title, visible=False, width=300, height=300)
            with self._window.frame:
                with ui.VStack():                   # window.frame shows a single child
                    self._table_frame = ui.Frame(build_fn=self._build_table)
                    self._button = ui.Button("Update", clicked_fn=self._update_macs)

    def _update_macs(self):
        """Read the MAC typed in every row and hand the edited ones to the extension, which writes them to USD."""
        changes = {}
        for device_path, model in self._mac_models.items():
            typed = model.get_value_as_string().strip()
            if typed != self.robots_data[device_path]["mac"]:
                changes[device_path] = typed
        if changes and self._on_update_macs:
            self._on_update_macs(changes)

    def _build_table(self):
        """Build the rows from robots_data. Kit calls this when the frame is first shown and on every rebuild()."""
        self._mac_models = {}
        with ui.VStack(height=0, spacing=2):        # a Frame shows a single child: the rows go in this VStack
            for device_path, robot_data in self.robots_data.items():
                with ui.HStack(height=22):
                    ui.Label("MAC:", width=40)
                    model = ui.SimpleStringModel(robot_data["mac"])
                    self._mac_models[device_path] = model
                    ui.StringField(model, width=150)
                    ui.Label(str(device_path))

    def set_robots(self, robots_data):
        """Replace the table's data: {device prim path: {"mac": mac}}."""
        self.robots_data = robots_data
        if self._table_frame:                       # window already built: refresh now
            self._table_frame.rebuild()             # otherwise _build_table runs when the window opens

    def cleanup(self):
        """Clean up window and menu"""
        # destroy window
        if self._window is not None:
            self._window.destroy()
            self._window = None
            self._table_frame = None
            self._mac_models = {}
        # destroy menu
        if self._menu is not None:
            try:
                omni.kit.ui.get_editor_menu().remove_item(self._menu)
            except:
                omni.kit.ui.get_editor_menu().remove_item(self._menu_path)
            self._menu = None
