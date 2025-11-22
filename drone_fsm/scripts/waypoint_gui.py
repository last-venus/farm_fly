#!/usr/bin/env python3
import tkinter as tk
from tkinter import messagebox, filedialog
import yaml
import math
import platform

# ---------- 自定义 YAML Dumper（让 list 用 [x, y, z] 块格式） ----------
class FlowListDumper(yaml.SafeDumper):
    pass

def represent_list_flow(dumper, data):
    return dumper.represent_sequence("tag:yaml.org,2002:seq", data, flow_style=True)

FlowListDumper.add_representer(list, represent_list_flow)


class WaypointPlanner:
    def __init__(self, root):
        self.root = root
        self.root.title("📍 航点规划工具")

        # 顶部控制面板
        top = tk.Frame(root)
        top.pack(padx=8, pady=6, anchor=tk.W)

        tk.Label(top, text="场地长度 (m):").grid(row=0, column=0)
        self.length_entry = tk.Entry(top, width=6); self.length_entry.grid(row=0, column=1); self.length_entry.insert(0, "100")
        tk.Label(top, text="场地宽度 (m):").grid(row=0, column=2)
        self.width_entry = tk.Entry(top, width=6); self.width_entry.grid(row=0, column=3); self.width_entry.insert(0, "100")
        tk.Label(top, text="分辨率 (px/m):").grid(row=0, column=4)
        self.res_entry = tk.Entry(top, width=6); self.res_entry.grid(row=0, column=5); self.res_entry.insert(0, "40")
        tk.Button(top, text="创建场地", command=self.create_canvas).grid(row=0, column=6, padx=8)

        tk.Label(top, text="飞行高度 z (m):").grid(row=0, column=7)
        self.z_entry = tk.Entry(top, width=6); self.z_entry.grid(row=0, column=8); self.z_entry.insert(0, "2.0")

        tk.Button(top, text="导入 YAML", command=self.import_yaml).grid(row=0, column=9, padx=6)
        tk.Button(top, text="导出 YAML", command=self.export_yaml).grid(row=0, column=10, padx=6)
        tk.Button(top, text="清空航点", command=self.clear_waypoints).grid(row=0, column=11, padx=6)

        # 滚动画布
        self.frame_canvas = tk.Frame(root)
        self.frame_canvas.pack(fill=tk.BOTH, expand=True)

        self.h_scroll = tk.Scrollbar(self.frame_canvas, orient=tk.HORIZONTAL); self.h_scroll.pack(side=tk.BOTTOM, fill=tk.X)
        self.v_scroll = tk.Scrollbar(self.frame_canvas, orient=tk.VERTICAL); self.v_scroll.pack(side=tk.RIGHT, fill=tk.Y)

        self.canvas = tk.Canvas(self.frame_canvas, bg="white",
                                xscrollcommand=self.h_scroll.set,
                                yscrollcommand=self.v_scroll.set)
        self.canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        self.h_scroll.config(command=self.canvas.xview)
        self.v_scroll.config(command=self.canvas.yview)

        # 鼠标事件
        self.canvas.bind("<Enter>", lambda e: self.canvas.focus_set())
        self.canvas.bind("<Button-4>", self._linux_wheel_up)
        self.canvas.bind("<Button-5>", self._linux_wheel_down)
        self.canvas.bind("<MouseWheel>", self.on_mouse_wheel)
        self.canvas.bind("<Shift-MouseWheel>", self.on_mouse_wheel)
        self.canvas.bind("<Control-MouseWheel>", self.on_zoom)

        # 数据
        self.waypoints = []
        self.drag_index = None
        self.margin = 20
        self.scale_factor = 1.0
        self.grid_size = 40
        self.length = 100
        self.width = 100
        self.path_lines = []  # 存储航线线段对象

        tk.Label(root, text="说明：左键添加/拖动航点（自动贴格）；右键删除；Ctrl+滚轮缩放，Shift+滚轮横移。").pack(padx=8, pady=4, anchor=tk.W)

    # ------------------ 创建与绘制 ------------------
    def create_canvas(self):
        try:
            self.length = int(self.length_entry.get())
            self.width = int(self.width_entry.get())
            self.grid_size = int(self.res_entry.get())
            assert self.length > 0 and self.width > 0 and self.grid_size > 0
        except Exception:
            messagebox.showerror("错误", "请输入正整数的场地长、宽、分辨率。")
            return
        self.scale_factor = 1.0
        self.redraw_all()
        messagebox.showinfo("提示", "✅ 场地创建完成，左下为原点，x→右，y→上。")

    def redraw_all(self):
        self.canvas.delete("all")
        self.path_lines.clear()

        eff_grid = self.grid_size * self.scale_factor
        eff_margin = self.margin * self.scale_factor
        canvas_w = eff_margin*2 + self.length * eff_grid
        canvas_h = eff_margin*2 + self.width * eff_grid
        self.canvas.config(scrollregion=(0, 0, canvas_w, canvas_h))

        left = eff_margin
        bottom = canvas_h - eff_margin

        # 画网格
        for i in range(-self.length//2, self.length//2 + 1):
            x = canvas_w/2 + i * eff_grid
            self.canvas.create_line(x, eff_margin, x, canvas_h - eff_margin, fill="#e0e0e0")
            if i != 0:
                self.canvas.create_text(x, canvas_h/2 + 12, text=str(i), fill="#333", font=("Arial", 8))

        for j in range(-self.width//2, self.width//2 + 1):
            y = canvas_h/2 - j * eff_grid
            self.canvas.create_line(eff_margin, y, canvas_w - eff_margin, y, fill="#e0e0e0")
            if j != 0:
                self.canvas.create_text(canvas_w/2 - 12, y, text=str(j), fill="#333", font=("Arial", 8))

        # 画航线
        if len(self.waypoints) >= 2:
            for i in range(len(self.waypoints)-1):
                p1 = self.grid_to_canvas(self.waypoints[i]['x'], self.waypoints[i]['y'])
                p2 = self.grid_to_canvas(self.waypoints[i+1]['x'], self.waypoints[i+1]['y'])
                line = self.canvas.create_line(*p1, *p2, fill="#3498db", width=2)
                self.path_lines.append(line)

        # 画航点
        for w in self.waypoints:
            gx, gy = w['x'], w['y']
            cx, cy = self.grid_to_canvas(gx, gy)
            r = min(8*self.scale_factor, eff_grid//3)
            w['oval'] = self.canvas.create_oval(cx-r, cy-r, cx+r, cy+r, fill="#e74c3c", outline="#800")
            w['txt_coord'] = self.canvas.create_text(cx + r + 6, cy, text=f"({gx},{gy})", anchor="w", font=("Arial", max(8, int(9*self.scale_factor))))
            w['txt_num'] = self.canvas.create_text(cx, cy - 12*self.scale_factor, text=str(self.waypoints.index(w)+1), anchor="s", font=("Arial", max(9, int(9*self.scale_factor)), "bold"))

        # 绑定事件
        self.canvas.bind("<Button-1>", self.on_left_down)
        self.canvas.bind("<B1-Motion>", self.on_left_drag)
        self.canvas.bind("<ButtonRelease-1>", self.on_left_release)
        self.canvas.bind("<Button-3>", self.on_right_click)

    def grid_to_canvas(self, gx, gy):
        eff_grid = self.grid_size * self.scale_factor
        eff_margin = self.margin * self.scale_factor
        canvas_w = eff_margin*2 + self.length * eff_grid
        canvas_h = eff_margin*2 + self.width * eff_grid
        cx = canvas_w / 2 + gx * eff_grid
        cy = canvas_h / 2 - gy * eff_grid
        return cx, cy


    def canvas_to_grid(self, cx, cy):
        eff_grid = self.grid_size * self.scale_factor
        eff_margin = self.margin * self.scale_factor
        canvas_w = eff_margin*2 + self.length * eff_grid
        canvas_h = eff_margin*2 + self.width * eff_grid
        gx = int(round((cx - canvas_w/2) / eff_grid))
        gy = int(round((canvas_h/2 - cy) / eff_grid))
        # 限制范围
        gx = max(-self.length//2, min(self.length//2, gx))
        gy = max(-self.width//2, min(self.width//2, gy))
        return gx, gy



    # ------------------ 航点操作 ------------------
    def add_waypoint_at(self, gx, gy, reorder=True):
        if any(w['x']==gx and w['y']==gy for w in self.waypoints):
            return
        self.waypoints.append({'x':gx,'y':gy,'oval':None,'txt_coord':None,'txt_num':None})
        if reorder:
            self.redraw_all()

    def remove_waypoint_at(self, gx, gy):
        for i, w in enumerate(self.waypoints):
            if w['x']==gx and w['y']==gy:
                del self.waypoints[i]
                self.redraw_all()
                return

    def clear_waypoints(self):
        self.waypoints.clear()
        self.redraw_all()

    # ------------------ 鼠标事件 ------------------
    def on_left_down(self, event):
        canvas_x = self.canvas.canvasx(event.x)
        canvas_y = self.canvas.canvasy(event.y)
        idx = self.find_point_index_by_pixel(canvas_x, canvas_y)
        if idx is not None:
            self.drag_index = idx
        else:
            gx, gy = self.canvas_to_grid(canvas_x, canvas_y)
            self.add_waypoint_at(gx, gy)

    def on_left_drag(self, event):
        if self.drag_index is None:
            return
        canvas_x = self.canvas.canvasx(event.x)
        canvas_y = self.canvas.canvasy(event.y)
        gx, gy = self.canvas_to_grid(canvas_x, canvas_y)
        self.waypoints[self.drag_index]['x'] = gx
        self.waypoints[self.drag_index]['y'] = gy
        self.redraw_all()

    def on_left_release(self, event):
        self.drag_index = None

    def on_right_click(self, event):
        canvas_x = self.canvas.canvasx(event.x)
        canvas_y = self.canvas.canvasy(event.y)
        gx, gy = self.canvas_to_grid(canvas_x, canvas_y)
        self.remove_waypoint_at(gx, gy)

    def find_point_index_by_pixel(self, cx, cy):
        sel_radius = max(10*self.scale_factor, (self.grid_size*self.scale_factor)//2)
        for i, w in enumerate(self.waypoints):
            wx, wy = self.grid_to_canvas(w['x'], w['y'])
            if (cx - wx)**2 + (cy - wy)**2 <= sel_radius**2:
                return i
        return None

    # ------------------ 滚轮与缩放 ------------------
    def _linux_wheel_up(self, event):
        if event.state & 0x0004:
            self._zoom_at(event.x, event.y, 1.1)
        elif event.state & 0x0001:
            self.canvas.xview_scroll(-3, "units")
        else:
            self.canvas.yview_scroll(-3, "units")

    def _linux_wheel_down(self, event):
        if event.state & 0x0004:
            self._zoom_at(event.x, event.y, 0.9)
        elif event.state & 0x0001:
            self.canvas.xview_scroll(3, "units")
        else:
            self.canvas.yview_scroll(3, "units")

    def on_mouse_wheel(self, event):
        shift = (event.state & 0x0001) != 0
        ctrl = (event.state & 0x0004) != 0 or (event.state & 0x0008) != 0
        if ctrl:
            return
        delta = event.delta
        if platform.system() == 'Darwin':
            delta = -delta
        units = -1 if delta > 0 else 1
        if shift:
            self.canvas.xview_scroll(units * 3, "units")
        else:
            self.canvas.yview_scroll(units * 3, "units")

    def on_zoom(self, event):
        factor = 1.1 if event.delta > 0 else 0.9
        if platform.system() == 'Darwin':
            factor = 1.0 / factor
        self._zoom_at(event.x, event.y, factor)

    def _zoom_at(self, screen_x, screen_y, factor):
        self.scale_factor = max(0.1, min(5.0, self.scale_factor * factor))
        self.redraw_all()

    # ------------------ 导入导出 ------------------
    def import_yaml(self):
        fname = filedialog.askopenfilename(title="选择 YAML 文件", filetypes=[("YAML files","*.yaml *.yml")])
        if not fname: return
        try:
            with open(fname,'r') as f:
                data = yaml.safe_load(f)
            wps = data.get('waypoints',[])
            if not isinstance(wps, list):
                raise ValueError("waypoints 格式错误")
            self.clear_waypoints()
            for p in wps:
                if len(p) < 2:
                    continue
                gx = int(p[0]); gy = int(p[1])
                self.add_waypoint_at(gx, gy, reorder=False)
            self.redraw_all()
            messagebox.showinfo("导入成功", f"已导入 {len(self.waypoints)} 个航点")
        except Exception as e:
            messagebox.showerror("错误", f"导入失败: {e}")

    def export_yaml(self):
        if not self.waypoints:
            messagebox.showerror("错误", "请先添加航点！")
            return
        try:
            z = float(self.z_entry.get())
        except:
            messagebox.showerror("错误", "请输入有效的高度 z")
            return

        out_list = [[int(w['x']), int(w['y']), float(z)] for w in self.waypoints]
        data = {'waypoints': out_list}
        fname = filedialog.asksaveasfilename(defaultextension=".yaml", filetypes=[("YAML files","*.yaml *.yml")])
        if not fname:
            return
        try:
            with open(fname, 'w') as f:
                yaml.dump(data, f, sort_keys=False, allow_unicode=True, Dumper=FlowListDumper, default_flow_style=False)
            messagebox.showinfo("导出成功", f"✅ 已保存 {len(out_list)} 个航点到\n{fname}")
        except Exception as e:
            messagebox.showerror("错误", f"保存失败: {e}")


if __name__=="__main__":
    root = tk.Tk()
    root.geometry("1000x700")
    app = WaypointPlanner(root)
    root.mainloop()
