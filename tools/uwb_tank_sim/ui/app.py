from __future__ import annotations

import json
import queue
import threading
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

import matplotlib

matplotlib.use("TkAgg")
import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from matplotlib.patches import Circle

from ..controller_twin.config import SimConfig
from ..protocol.telemetry import TelemetryAck, TelemetryCodec
from ..scenarios import BatchReport, ScenarioRunner
from ..sim_core.engine import SimulatorEngine

SECTION_LABELS = {
    "scene": "场景参数",
    "mechanical": "机械参数",
    "uwb": "UWB 参数",
    "filters": "滤波参数",
    "navigation": "导航参数",
    "wheel": "轮速闭环参数",
    "safety": "安全保护参数",
    "runtime": "运行参数",
    "disturbance": "扰动参数",
}

FIELD_LABELS = {
    ("scene", "diameter_m"): "油罐直径（米）",
    ("scene", "center_x_m"): "圆心 X 坐标（米）",
    ("scene", "center_y_m"): "圆心 Y 坐标（米）",
    ("mechanical", "wheel_radius_m"): "轮半径（米）",
    ("mechanical", "track_width_m"): "轮距（米）",
    ("mechanical", "steps_per_rev"): "电机每转步数",
    ("mechanical", "microsteps"): "细分数",
    ("mechanical", "encoder_counts_per_rev"): "编码器每转计数",
    ("mechanical", "left_encoder_reverse"): "左编码器方向反转",
    ("mechanical", "right_encoder_reverse"): "右编码器方向反转",
    ("mechanical", "left_motor_reverse"): "左电机方向反转",
    ("mechanical", "right_motor_reverse"): "右电机方向反转",
    ("uwb", "update_hz"): "UWB 刷新频率（Hz）",
    ("uwb", "noise_std_m"): "UWB 噪声标准差（米）",
    ("uwb", "dropout_rate"): "UWB 丢包概率",
    ("uwb", "outlier_probability"): "UWB 离群点概率",
    ("uwb", "outlier_scale_m"): "UWB 离群点偏移（米）",
    ("uwb", "stale_timeout_s"): "UWB 陈旧超时（秒）",
    ("uwb", "fault_timeout_s"): "UWB 故障超时（秒）",
    ("filters", "position_alpha"): "位置滤波系数",
    ("filters", "speed_alpha"): "速度滤波系数",
    ("filters", "yaw_alpha"): "航向滤波系数",
    ("filters", "jump_base_m"): "坐标跳变基础门限（米）",
    ("filters", "jump_speed_mps"): "随速度增加的跳变门限",
    ("filters", "pose_hold_valid_s"): "位姿保持有效时间（秒）",
    ("navigation", "distance_pid_kp"): "距离 PID 比例系数",
    ("navigation", "distance_pid_ki"): "距离 PID 积分系数",
    ("navigation", "distance_pid_kd"): "距离 PID 微分系数",
    ("navigation", "heading_pid_kp"): "航向 PID 比例系数",
    ("navigation", "heading_pid_ki"): "航向 PID 积分系数",
    ("navigation", "heading_pid_kd"): "航向 PID 微分系数",
    ("navigation", "max_linear_mps"): "最大线速度（米/秒）",
    ("navigation", "max_angular_rps"): "最大角速度（弧度/秒）",
    ("navigation", "align_enter_deg"): "进入原地对准角度（度）",
    ("navigation", "align_exit_deg"): "退出原地对准角度（度）",
    ("navigation", "arrival_radius_m"): "到点判断半径（米）",
    ("navigation", "final_accept_radius_m"): "最终接受半径（米）",
    ("navigation", "arrival_hold_s"): "到点保持时间（秒）",
    ("navigation", "waypoint_pause_s"): "航点切换停顿时间（秒）",
    ("wheel", "max_wheel_linear_mps"): "单轮最大线速度（米/秒）",
    ("wheel", "stepper_accel_steps_s2"): "步进加速度（步/秒²）",
    ("wheel", "wheel_speed_kp"): "轮速 PI 比例系数",
    ("wheel", "wheel_speed_ki"): "轮速 PI 积分系数",
    ("wheel", "wheel_speed_integral_limit"): "轮速 PI 积分限幅",
    ("wheel", "encoder_sample_period_s"): "编码器采样周期（秒）",
    ("safety", "stall_command_steps_s"): "卡滞判定命令阈值（步/秒）",
    ("safety", "stall_feedback_steps_s"): "卡滞判定反馈阈值（步/秒）",
    ("safety", "motor_stall_timeout_s"): "卡滞持续时间阈值（秒）",
    ("runtime", "step_dt_s"): "仿真步长（秒）",
    ("runtime", "telemetry_period_s"): "遥测刷新周期（秒）",
    ("runtime", "manual_drive_timeout_s"): "手动控制保持时间（秒）",
    ("runtime", "wheel_response_tau_s"): "电机响应时间常数（秒）",
    ("runtime", "imu_noise_std_deg"): "IMU 噪声标准差（度）",
    ("runtime", "render_history_s"): "轨迹保留时长（秒）",
    ("runtime", "target_hz"): "目标刷新率（Hz）",
    ("disturbance", "default_slip_ratio"): "默认打滑比例",
}

NAV_STATE_LABELS = {
    "INIT": "初始化",
    "IDLE": "空闲",
    "WAIT_UWB": "等待 UWB",
    "ALIGN": "原地对准",
    "DRIVE": "前往目标",
    "WAYPOINT_ARRIVED": "航点到达",
    "MISSION_DONE": "任务完成",
    "FAULT": "故障",
}

SAFETY_LABELS = {
    "fault_active": "故障激活",
    "estop_latched": "急停锁定",
    "uwb_timeout": "UWB 超时",
    "uwb_unreliable": "UWB 数据不可靠",
    "insufficient_anchors": "可用基站不足",
    "pose_invalid": "位姿无效",
    "solve_invalid": "坐标解算失败",
    "motor_stall": "电机卡滞",
    "encoder_fault": "编码器异常",
}


class TankSimApp:
    def __init__(self) -> None:
        self.root = tk.Tk()
        self.root.title("UWB 油罐检修辅助机器人仿真上位机")
        self.root.geometry("1600x940")

        self.config = SimConfig.default()
        self.engine = SimulatorEngine(self.config)
        self.telemetry_codec = TelemetryCodec()
        self.running = False
        self.batch_queue: "queue.Queue[BatchReport]" = queue.Queue()
        self.last_batch_report: BatchReport | None = None
        self.parameter_vars: dict[tuple[str, str], tk.StringVar] = {}

        self._build_layout()
        self._build_parameter_panel()
        self._refresh_views()
        self._schedule_tick()

    def _build_layout(self) -> None:
        self.root.columnconfigure(1, weight=1)
        self.root.rowconfigure(0, weight=1)

        control_frame = ttk.Frame(self.root, padding=8)
        control_frame.grid(row=0, column=0, sticky="nsw")
        control_frame.rowconfigure(2, weight=1)

        right_frame = ttk.Frame(self.root, padding=8)
        right_frame.grid(row=0, column=1, sticky="nsew")
        right_frame.rowconfigure(0, weight=1)
        right_frame.columnconfigure(0, weight=1)

        button_frame = ttk.LabelFrame(control_frame, text="运行控制", padding=8)
        button_frame.grid(row=0, column=0, sticky="ew")

        ttk.Button(button_frame, text="开始运行", command=self._start).grid(row=0, column=0, padx=2, pady=2)
        ttk.Button(button_frame, text="暂停", command=self._pause).grid(row=0, column=1, padx=2, pady=2)
        ttk.Button(button_frame, text="复位", command=self._reset).grid(row=0, column=2, padx=2, pady=2)
        ttk.Button(button_frame, text="单步执行", command=self._single_step).grid(row=0, column=3, padx=2, pady=2)
        ttk.Button(button_frame, text="恢复默认参数", command=self._restore_defaults).grid(row=1, column=0, columnspan=2, sticky="ew", padx=2, pady=2)
        ttk.Button(button_frame, text="保存参数配置", command=self._save_config).grid(row=1, column=2, sticky="ew", padx=2, pady=2)
        ttk.Button(button_frame, text="加载参数配置", command=self._load_config).grid(row=1, column=3, sticky="ew", padx=2, pady=2)

        disturbance_frame = ttk.LabelFrame(control_frame, text="扰动开关", padding=8)
        disturbance_frame.grid(row=1, column=0, sticky="ew", pady=(8, 0))

        self.noise_var = tk.BooleanVar(value=True)
        self.dropout_var = tk.BooleanVar(value=False)
        self.outlier_var = tk.BooleanVar(value=False)
        self.left_stall_var = tk.BooleanVar(value=False)
        self.right_stall_var = tk.BooleanVar(value=False)
        self.slip_var = tk.DoubleVar(value=0.0)

        ttk.Checkbutton(disturbance_frame, text="UWB 测距噪声", variable=self.noise_var, command=self._apply_disturbances).grid(row=0, column=0, sticky="w")
        ttk.Checkbutton(disturbance_frame, text="UWB 丢测", variable=self.dropout_var, command=self._apply_disturbances).grid(row=0, column=1, sticky="w")
        ttk.Checkbutton(disturbance_frame, text="UWB 离群点", variable=self.outlier_var, command=self._apply_disturbances).grid(row=0, column=2, sticky="w")
        ttk.Checkbutton(disturbance_frame, text="左轮卡滞", variable=self.left_stall_var, command=self._apply_disturbances).grid(row=1, column=0, sticky="w")
        ttk.Checkbutton(disturbance_frame, text="右轮卡滞", variable=self.right_stall_var, command=self._apply_disturbances).grid(row=1, column=1, sticky="w")
        ttk.Label(disturbance_frame, text="打滑比例").grid(row=2, column=0, sticky="w")
        ttk.Scale(disturbance_frame, from_=0.0, to=0.5, variable=self.slip_var, command=lambda _v: self._apply_disturbances()).grid(
            row=2, column=1, columnspan=2, sticky="ew"
        )

        notebook = ttk.Notebook(control_frame)
        notebook.grid(row=2, column=0, sticky="nsew", pady=(8, 0))

        self.status_tab = ttk.Frame(notebook)
        self.params_tab = ttk.Frame(notebook)
        self.batch_tab = ttk.Frame(notebook)
        notebook.add(self.status_tab, text="状态总览")
        notebook.add(self.params_tab, text="参数调节")
        notebook.add(self.batch_tab, text="批量评测")

        self.status_text = tk.Text(self.status_tab, width=48, height=30)
        self.status_text.pack(fill="both", expand=True)

        self._build_batch_tab()

        self.figure = Figure(figsize=(10.5, 8.5), dpi=100)
        self.ax_scene = self.figure.add_subplot(221)
        self.ax_pos = self.figure.add_subplot(222)
        self.ax_heading = self.figure.add_subplot(223)
        self.ax_wheels = self.figure.add_subplot(224)
        self.figure.tight_layout()
        self.canvas = FigureCanvasTkAgg(self.figure, master=right_frame)
        self.canvas.get_tk_widget().grid(row=0, column=0, sticky="nsew")
        self.canvas.mpl_connect("button_press_event", self._on_scene_click)

    def _build_batch_tab(self) -> None:
        frame = self.batch_tab
        ttk.Button(frame, text="运行默认批量评测", command=self._run_batch_suite).pack(fill="x", pady=4)
        ttk.Button(frame, text="导出批测结果", command=self._export_batch_csv).pack(fill="x", pady=4)
        ttk.Button(frame, text="进入标定模式", command=lambda: self._send_command(self.telemetry_codec.encode_calibration_mode(True))).pack(fill="x", pady=4)
        ttk.Button(frame, text="退出标定模式", command=lambda: self._send_command(self.telemetry_codec.encode_calibration_mode(False))).pack(fill="x", pady=4)
        ttk.Button(frame, text="航向置零", command=lambda: self._send_command(self.telemetry_codec.encode_zero_imu())).pack(fill="x", pady=4)
        ttk.Button(frame, text="编码器清零", command=lambda: self._send_command(self.telemetry_codec.encode_reset_encoder())).pack(fill="x", pady=4)
        self.batch_text = tk.Text(frame, width=48, height=22)
        self.batch_text.pack(fill="both", expand=True, pady=(8, 0))

    def _build_parameter_panel(self) -> None:
        canvas = tk.Canvas(self.params_tab, highlightthickness=0)
        scrollbar = ttk.Scrollbar(self.params_tab, orient="vertical", command=canvas.yview)
        inner = ttk.Frame(canvas)
        inner.bind("<Configure>", lambda _event: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.create_window((0, 0), window=inner, anchor="nw")
        canvas.configure(yscrollcommand=scrollbar.set)
        canvas.pack(side="left", fill="both", expand=True)
        scrollbar.pack(side="right", fill="y")

        for section_name, section_obj in self.config.section_items():
            group = ttk.LabelFrame(inner, text=SECTION_LABELS.get(section_name, section_name), padding=6)
            group.pack(fill="x", padx=4, pady=4)
            for row, (field_name, value) in enumerate(vars(section_obj).items()):
                display_name = FIELD_LABELS.get((section_name, field_name), field_name)
                ttk.Label(group, text=display_name).grid(row=row, column=0, sticky="w", padx=2, pady=2)
                var = tk.StringVar(value=self._format_param_value(value))
                entry = ttk.Entry(group, textvariable=var, width=16)
                entry.grid(row=row, column=1, sticky="ew", padx=2, pady=2)
                entry.bind("<FocusOut>", lambda _event, s=section_name, f=field_name, v=var: self._update_param(s, f, v))
                entry.bind("<Return>", lambda _event, s=section_name, f=field_name, v=var: self._update_param(s, f, v))
                self.parameter_vars[(section_name, field_name)] = var

    @staticmethod
    def _format_param_value(value: object) -> str:
        if isinstance(value, bool):
            return "开" if value else "关"
        if isinstance(value, float):
            return f"{value:g}"
        return str(value)

    def _update_param(self, section_name: str, field_name: str, var: tk.StringVar) -> None:
        try:
            self.config.update_value(section_name, field_name, var.get())
            latest = getattr(getattr(self.config, section_name), field_name)
            var.set(self._format_param_value(latest))
            self.engine.config = self.config
            self.engine.refresh_static_components()
            self._apply_disturbances()
        except Exception:
            current_value = getattr(getattr(self.config, section_name), field_name)
            var.set(self._format_param_value(current_value))
            display_name = FIELD_LABELS.get((section_name, field_name), field_name)
            messagebox.showerror("参数错误", f"参数“{display_name}”的输入格式不正确，请重新输入。")

    def _apply_disturbances(self) -> None:
        self.engine.disturbance.enable_noise = self.noise_var.get()
        self.engine.disturbance.enable_dropout = self.dropout_var.get()
        self.engine.disturbance.enable_outlier = self.outlier_var.get()
        self.engine.disturbance.left_stall = self.left_stall_var.get()
        self.engine.disturbance.right_stall = self.right_stall_var.get()
        self.engine.disturbance.slip_ratio = float(self.slip_var.get())

    def _send_command(self, frame: bytes) -> None:
        responses = self.engine.submit_telemetry_command(frame)
        for response in responses:
            try:
                decoded = self.telemetry_codec.decode_frame(response)
                if isinstance(decoded, TelemetryAck):
                    self.batch_text.insert("end", f"命令应答：命令 0x{decoded.command:02X}，结果 = {decoded.result}\n")
                    self.batch_text.see("end")
            except Exception:
                continue
        self._refresh_views()

    def _start(self) -> None:
        self.running = True

    def _pause(self) -> None:
        self.running = False

    def _reset(self) -> None:
        self.running = False
        self.engine = SimulatorEngine(self.config)
        self._apply_disturbances()
        self._refresh_views()

    def _single_step(self) -> None:
        self.engine.step()
        self._refresh_views()

    def _restore_defaults(self) -> None:
        self.config = SimConfig.default()
        for (section_name, field_name), var in self.parameter_vars.items():
            var.set(self._format_param_value(getattr(getattr(self.config, section_name), field_name)))
        self.engine = SimulatorEngine(self.config)
        self._apply_disturbances()
        self._refresh_views()

    def _save_config(self) -> None:
        path = filedialog.asksaveasfilename(defaultextension=".json", filetypes=[("参数配置文件", "*.json")])
        if path:
            self.config.save_json(path)

    def _load_config(self) -> None:
        path = filedialog.askopenfilename(filetypes=[("参数配置文件", "*.json")])
        if path:
            self.config = SimConfig.load_json(path)
            for (section_name, field_name), var in self.parameter_vars.items():
                var.set(self._format_param_value(getattr(getattr(self.config, section_name), field_name)))
            self.engine = SimulatorEngine(self.config)
            self._apply_disturbances()
            self._refresh_views()

    def _run_batch_suite(self) -> None:
        def worker() -> None:
            report = ScenarioRunner(self.config).run_default_suite()
            self.batch_queue.put(report)

        threading.Thread(target=worker, daemon=True).start()
        self.batch_text.insert("end", "批量评测开始运行，请稍候……\n")
        self.batch_text.see("end")

    def _export_batch_csv(self) -> None:
        if self.last_batch_report is None:
            messagebox.showinfo("提示", "请先运行一次批量评测。")
            return
        path = filedialog.asksaveasfilename(defaultextension=".csv", filetypes=[("批测结果文件", "*.csv")])
        if not path:
            return
        with open(path, "w", encoding="utf-8", newline="") as fp:
            fp.write("场景名称,是否成功,最终位置误差(米),最大超调(米),收敛时间(秒),路径长度比,航向震荡次数,故障标志\n")
            for result in self.last_batch_report.results:
                fp.write(
                    f"{result.name},{int(result.success)},{result.final_position_error_m:.4f},"
                    f"{result.max_overshoot_m:.4f},{result.settle_time_s:.3f},"
                    f"{result.path_length_ratio:.3f},{result.heading_oscillations},\"{result.fault_flags}\"\n"
                )

    def _handle_batch_results(self) -> None:
        try:
            while True:
                report = self.batch_queue.get_nowait()
                self.last_batch_report = report
                self.batch_text.insert("end", f"\n生成时间：{report.generated_at}\n")
                self.batch_text.insert("end", f"成功率：{report.success_rate * 100.0:.1f}%\n")
                self.batch_text.insert("end", f"平均最终误差：{report.average_error_m:.3f} 米\n")
                self.batch_text.insert("end", "典型场景结果：\n")
                for result in report.results[:12]:
                    self.batch_text.insert(
                        "end",
                        f"  {result.name}：成功={int(result.success)}，最终误差={result.final_position_error_m:.3f} 米，"
                        f"最大超调={result.max_overshoot_m:.3f} 米，收敛时间={result.settle_time_s:.2f} 秒，"
                        f"路径长度比={result.path_length_ratio:.2f}，航向震荡次数={result.heading_oscillations}，"
                        f"故障标志={result.fault_flags or '无'}\n",
                    )
                self.batch_text.insert("end", "如需完整结果，请导出 CSV。\n")
                self.batch_text.see("end")
        except queue.Empty:
            return

    def _on_scene_click(self, event) -> None:
        if event.inaxes != self.ax_scene or event.xdata is None or event.ydata is None:
            return
        if self.engine.set_target(float(event.xdata), float(event.ydata)):
            self.running = True
            self._refresh_views()

    def _schedule_tick(self) -> None:
        self._tick()
        interval_ms = max(int(self.config.runtime.step_dt_s * 1000.0), 20)
        self.root.after(interval_ms, self._schedule_tick)

    def _tick(self) -> None:
        if self.running:
            self.engine.step()
        self._handle_batch_results()
        self._refresh_views()

    def _refresh_views(self) -> None:
        snapshot = self.engine.controller.get_snapshot()
        self._update_status_text(snapshot)
        self._draw_scene(snapshot)
        self._draw_timeseries()
        self.canvas.draw_idle()

    def _format_nav_state(self, nav_state: str) -> str:
        return NAV_STATE_LABELS.get(nav_state, nav_state)

    def _format_target(self, target) -> str:
        if target is None:
            return "无"
        return f"({target[0]:.3f}, {target[1]:.3f}) 米"

    def _format_safety(self, flags: dict[str, bool]) -> str:
        enabled = [SAFETY_LABELS.get(name, name) for name, state in flags.items() if state]
        return "正常" if not enabled else "、".join(enabled)

    def _update_status_text(self, snapshot) -> None:
        lines = [
            f"仿真时间：{snapshot.sim_time_s:.2f} 秒",
            f"导航状态：{self._format_nav_state(snapshot.nav_state)}",
            f"标定模式：{'开启' if snapshot.calibration_mode else '关闭'}",
            f"路线激活：{'是' if snapshot.route_active else '否'}",
            f"当前航点序号：{snapshot.route_index + 1 if snapshot.route_active else 0} / {snapshot.route_count}",
            f"位姿有效：{'是' if snapshot.pose_valid else '否'}",
            f"航向有效：{'是' if snapshot.yaw_valid else '否'}",
            f"估计位置：({snapshot.pose_estimate.x_m:.3f}, {snapshot.pose_estimate.y_m:.3f}) 米",
            f"真实位置：({self.engine.truth.pose.x_m:.3f}, {self.engine.truth.pose.y_m:.3f}) 米",
            f"真实航向：{self.engine.truth.pose.yaw_deg:.2f} 度",
            f"估计航向：{snapshot.pose_estimate.yaw_deg:.2f} 度",
            f"当前目标：{self._format_target(snapshot.target)}",
            f"目标航向：{snapshot.target_heading_deg:.2f} 度",
            f"位置误差：{snapshot.position_error_m:.3f} 米",
            f"航向误差：{snapshot.heading_error_deg:.2f} 度",
            f"是否原地对准：{'是' if snapshot.rotating_only else '否'}",
            f"UWB 有效掩码：0x{snapshot.valid_mask:02X}",
            f"UWB 解算有效：{'是' if snapshot.solve_ok else '否'}",
            f"左轮命令步频：{snapshot.left_command_steps_s:.1f} 步/秒",
            f"右轮命令步频：{snapshot.right_command_steps_s:.1f} 步/秒",
            f"左轮驱动步频：{snapshot.left_drive_steps_s:.1f} 步/秒",
            f"右轮驱动步频：{snapshot.right_drive_steps_s:.1f} 步/秒",
            f"左轮反馈步频：{snapshot.left_measured_steps_s:.1f} 步/秒",
            f"右轮反馈步频：{snapshot.right_measured_steps_s:.1f} 步/秒",
            f"安全状态：{self._format_safety(snapshot.safety_flags)}",
            "",
            "调参目标提示：",
            "1. 距离 PID：到点快，但不能明显冲过目标后再折返。",
            "2. 航向 PID：转向果断，但不能出现连续摆头。",
            "3. 轮速闭环 PI：左右轮反馈要尽快贴近命令，不持续落后，也不高频抖动。",
            "4. 滤波参数：轨迹应平滑，但点击新目标后不能明显拖尾。",
            "5. 对准阈值：大角度时先转再走，小角度时不应频繁切换状态。",
        ]
        self.status_text.delete("1.0", "end")
        self.status_text.insert("1.0", "\n".join(lines))

    def _draw_scene(self, snapshot) -> None:
        ax = self.ax_scene
        ax.clear()

        theta = np.linspace(0.0, 2.0 * np.pi, 200)
        radius = self.engine.scene.radius_m
        center_x = self.engine.scene.center_x_m
        center_y = self.engine.scene.center_y_m
        ax.plot(center_x + radius * np.cos(theta), center_y + radius * np.sin(theta), color="#2f4f4f")

        for anchor_id, (anchor_x, anchor_y) in self.engine.scene.anchors.items():
            ax.scatter([anchor_x], [anchor_y], c="#8b0000", s=80)
            ax.text(anchor_x + 0.05, anchor_y + 0.05, f"基站 A{anchor_id}")

        truth = self.engine.truth.pose
        ax.scatter([truth.x_m], [truth.y_m], c="#1f77b4", s=80, label="小车真值")
        ax.arrow(
            truth.x_m,
            truth.y_m,
            0.18 * np.cos(np.deg2rad(truth.yaw_deg)),
            0.18 * np.sin(np.deg2rad(truth.yaw_deg)),
            width=0.015,
            color="#1f77b4",
            length_includes_head=True,
        )
        if self.engine.truth.path_history:
            xs, ys = zip(*self.engine.truth.path_history)
            ax.plot(xs, ys, color="#1f77b4", alpha=0.7, linewidth=1.2, label="历史轨迹")

        ax.scatter([snapshot.pose_estimate.x_m], [snapshot.pose_estimate.y_m], c="#ff7f0e", s=60, label="UWB/控制估计")
        if snapshot.target is not None:
            ax.scatter([snapshot.target[0]], [snapshot.target[1]], c="#2ca02c", s=70, marker="x", label="当前目标点")
        if self.engine.last_uwb_result is not None:
            ax.add_patch(
                Circle(
                    (self.engine.last_uwb_result.x_m, self.engine.last_uwb_result.y_m),
                    max(self.engine.last_uwb_result.error_m, 0.03),
                    fill=False,
                    linestyle="--",
                    linewidth=1.0,
                    color="#ff7f0e",
                    alpha=0.6,
                )
            )

        ax.set_title("圆柱油罐场景（在圆内单击设置目标点）")
        ax.set_aspect("equal", adjustable="box")
        ax.set_xlim(center_x - radius - 0.3, center_x + radius + 0.3)
        ax.set_ylim(0.0 - 0.3, self.engine.scene.diameter_m + 0.3)
        ax.grid(True, linestyle=":", alpha=0.4)
        ax.legend(loc="upper right", fontsize=8)

    def _draw_timeseries(self) -> None:
        history = self.engine.history
        if not history.time_s:
            return

        self.ax_pos.clear()
        self.ax_heading.clear()
        self.ax_wheels.clear()

        self.ax_pos.plot(history.time_s, history.position_error_m, label="位置误差", color="#d62728")
        self.ax_pos.plot(history.time_s, history.uwb_error_m, label="UWB 解算误差", color="#9467bd")
        self.ax_pos.set_title("位置误差与 UWB 解算误差")
        self.ax_pos.grid(True, linestyle=":", alpha=0.4)
        self.ax_pos.legend(fontsize=8)

        self.ax_heading.plot(history.time_s, history.heading_error_deg, color="#2ca02c", label="航向误差")
        self.ax_heading.set_title("航向误差")
        self.ax_heading.grid(True, linestyle=":", alpha=0.4)
        self.ax_heading.legend(fontsize=8)

        self.ax_wheels.plot(history.time_s, history.left_command_steps_s, label="左轮命令", color="#1f77b4")
        self.ax_wheels.plot(history.time_s, history.right_command_steps_s, label="右轮命令", color="#ff7f0e")
        self.ax_wheels.plot(history.time_s, history.left_feedback_steps_s, "--", label="左轮反馈", color="#1f77b4", alpha=0.6)
        self.ax_wheels.plot(history.time_s, history.right_feedback_steps_s, "--", label="右轮反馈", color="#ff7f0e", alpha=0.6)
        self.ax_wheels.set_title("左右轮命令与反馈")
        self.ax_wheels.grid(True, linestyle=":", alpha=0.4)
        self.ax_wheels.legend(fontsize=8)

    def run(self) -> None:
        self.root.mainloop()


def launch_app() -> None:
    TankSimApp().run()
