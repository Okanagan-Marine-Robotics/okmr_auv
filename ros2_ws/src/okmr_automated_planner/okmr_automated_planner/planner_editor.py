#!/usr/bin/env python3
"""Desktop editor for OKMR state machine files. Requires Python with Tk and PyYAML."""
import copy
import os
from tempfile import NamedTemporaryFile
from pathlib import Path
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
import yaml
from okmr_automated_planner.machine_config_file_parser import validate_config


COLUMNS = {"states": ("name", "timeout", "config_path"),
           "transitions": ("source", "trigger", "dest")}


class PlannerEditor:
    def __init__(self, window):
        self.window = window
        window.title("OKMR mission editor")
        window.minsize(660, 480)
        self.name = tk.StringVar(value="root")
        self.body = {"states": [], "transitions": []}
        self.tables = {}
        self.dirty = False
        self.path = None
        toolbar = ttk.Frame(window, padding=8)
        toolbar.pack(fill="x")
        for label, action in (("Open YAML", self.load), ("Export YAML", self.save)):
            ttk.Button(toolbar, text=label, command=action).pack(side="right", padx=3)
        ttk.Label(toolbar, text="Machine").pack(side="left")
        ttk.Entry(toolbar, textvariable=self.name, width=26).pack(side="left", padx=6)
        self.name.trace_add("write", lambda *_: self.changed())
        for section, columns in COLUMNS.items():
            panel = ttk.LabelFrame(window, text=section.title(), padding=6)
            panel.pack(fill="both", expand=True, padx=8, pady=4)
            table = ttk.Treeview(panel, columns=columns, show="headings", selectmode="browse", height=6)
            for field in columns:
                table.heading(field, text=field)
                table.column(field, width=175, stretch=True)
            scroll = ttk.Scrollbar(panel, orient="vertical", command=table.yview)
            table.configure(yscrollcommand=scroll.set)
            scroll.pack(side="right", fill="y")
            table.pack(fill="both", expand=True)
            self.tables[section] = table
            for action in ("Add", "Edit", "Remove"):
                ttk.Button(panel, text=action, command=lambda sec=section, a=action: self.edit(sec, a)).pack(side="left", pady=3)
            table.bind("<Double-1>", lambda _, sec=section: self.edit(sec, "Edit"))
        window.protocol("WM_DELETE_WINDOW", self.close)

    def changed(self):
        self.dirty = True

    def discard(self):
        return not self.dirty or messagebox.askyesno("Unsaved edits", "Discard your unsaved edits?", parent=self.window)

    def close(self):
        if self.discard():
            self.window.destroy()

    def refresh(self):
        for sec, table in self.tables.items():
            table.delete(*table.get_children())
            for i, row in enumerate(self.body.get(sec, [])):
                table.insert("", "end", iid=str(i), values=[row.get(k, "") for k in COLUMNS[sec]])

    def load(self):
        path = filedialog.askopenfilename(filetypes=[("YAML", "*.yaml *.yml"), ("All files", "*")])
        if not path or not self.discard():
            return
        try:
            document = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
            name = validate_config(document)
        except (ValueError, OSError, yaml.YAMLError) as exc:
            messagebox.showerror("Cannot open YAML", str(exc))
            return
        self.body, self.path = document[name], Path(path)
        self.name.set(name)
        self.dirty = False
        self.refresh()

    def save(self):
        document = {self.name.get().strip(): self.body}
        try:
            validate_config(document)
            path = filedialog.asksaveasfilename(defaultextension=".yaml", initialfile=self.name.get()+"-edited.yaml", filetypes=[("YAML", "*.yaml")])
            if not path:
                return
            rendered = yaml.safe_dump(document, sort_keys=False, allow_unicode=True)
            with NamedTemporaryFile("w", encoding="utf-8", dir=Path(path).parent, delete=False) as temp:
                temp_path = Path(temp.name)
                try:
                    temp.write(rendered)
                    temp.close()
                    os.replace(temp_path, path)
                finally:
                    temp_path.unlink(missing_ok=True)
        except (ValueError, OSError, yaml.YAMLError) as exc:
            messagebox.showerror("Cannot export YAML", str(exc))
            return
        self.path = Path(path)
        self.dirty = False
        self.window.title(f"OKMR mission editor — {self.path.name}")

    def apply_row(self, section, index, row):
        body = copy.deepcopy(self.body)
        rows = body.setdefault(section, [])
        if index is None:
            rows.append(row)
        elif row is None:
            del rows[index]
        else:
            previous = rows[index]
            rows[index] = row
            if section == "states" and previous["name"] != row.get("name"):
                for edge in body.get("transitions", []):
                    for endpoint in ("source", "dest"):
                        if edge[endpoint] == previous["name"]:
                            edge[endpoint] = row.get("name")
        validate_config({self.name.get().strip(): body})
        self.body = body
        self.changed()
        self.refresh()

    def edit(self, section, action):
        selected = self.tables[section].selection()
        if action != "Add" and not selected:
            messagebox.showinfo(action, "Select a row first.")
            return
        index = None if action == "Add" else int(selected[0])
        if action == "Remove":
            try:
                self.apply_row(section, index, None)
            except ValueError as exc:
                messagebox.showerror("Cannot remove row", str(exc))
            return
        existing = {} if index is None else self.body[section][index]
        dialog = tk.Toplevel(self.window)
        dialog.title(f"{action} {section[:-1]}")
        dialog.transient(self.window)
        dialog.grab_set()
        fields = {}
        for i, key in enumerate(COLUMNS[section]):
            ttk.Label(dialog, text=key).grid(row=i, column=0, sticky="w", padx=8)
            value = tk.StringVar(value=existing.get(key, ""))
            entry = ttk.Entry(dialog, textvariable=value, width=40)
            entry.grid(row=i, column=1, padx=8, pady=3)
            if i == 0:
                entry.focus_set()
            fields[key] = value

        def apply():
            try:
                row = {k: v.get().strip() for k, v in fields.items() if v.get().strip()}
                if "timeout" in row:
                    row["timeout"] = float(row["timeout"])
                self.apply_row(section, index, row)
            except ValueError as exc:
                messagebox.showerror("Invalid row", str(exc), parent=dialog)
                return
            dialog.destroy()

        ttk.Button(dialog, text="Apply", command=apply).grid(row=len(fields), column=1, sticky="e", padx=8, pady=6)
        dialog.bind("<Return>", lambda _: apply())
        dialog.bind("<Escape>", lambda _: dialog.destroy())


def main():
    window = tk.Tk()
    PlannerEditor(window)
    window.mainloop()


if __name__ == "__main__":
    main()
