import tkinter as tk
from tkinter import ttk, messagebox

from arduino_communication import ArduinoLink
from robot_kinematics import (
    inverse_kinematics,
    forward_kinematics,
    angles_to_pulses,
)
from position_manager import PositionManager
from robot_kinematics import maximum_reach_with_j2_limit

L1, L2 = 238.0, 144.0
ELBOW_RIGHT = True

# Restored GUI ranges (before the J2=-150 degree offset change)
J1_MIN, J1_MAX = -90.0, 90.0
J2_MIN, J2_MAX = -156.0, 156.0
Z_MIN, Z_MAX = 0.0, 204.0


class App:
    def __init__(self, root):
        self.root = root
        self.root.title("SCARA Robot Control")
        self.root.geometry("1250x900")
        self.root.minsize(1050, 780)

        self.link = ArduinoLink()
        self.saved = PositionManager()

        self.j1 = tk.DoubleVar(value=0.0)
        self.j2 = tk.DoubleVar(value=0.0)
        self.z = tk.DoubleVar(value=0.0)
        self.x = tk.StringVar(value="0")
        self.y = tk.StringVar(value="0")
        self.cart_z = tk.StringVar(value="0")
        self.speed = tk.IntVar(value=1000)
        self.accel = tk.IntVar(value=500)
        self.port = tk.StringVar()
        self.status = tk.StringVar(value="Disconnected")
        self.step = tk.DoubleVar(value=1.0)
        self.gripper_angle = tk.IntVar(value=90)
        self.gripper_status = tk.StringVar(value="Not commanded")

        self.build()
        self.refresh_ports()
        self.update_xy()
        self.refresh_saved()
        self.root.after(100, self.poll)
        self.root.protocol("WM_DELETE_WINDOW", self.close_window)

    def build(self):
        ttk.Label(
            self.root, text="SCARA ROBOT CONTROL",
            font=("Arial", 20, "bold")
        ).pack(pady=8)

        conn = ttk.LabelFrame(self.root, text="Arduino", padding=8)
        conn.pack(fill="x", padx=10)
        self.ports = ttk.Combobox(
            conn, textvariable=self.port, width=14, state="readonly"
        )
        self.ports.pack(side="left")
        ttk.Button(conn, text="Refresh", command=self.refresh_ports).pack(side="left", padx=4)
        ttk.Button(conn, text="Connect", command=self.connect).pack(side="left", padx=4)
        ttk.Button(conn, text="Disconnect", command=self.disconnect).pack(side="left", padx=4)
        ttk.Button(conn, text="HOME ALL", command=self.home).pack(side="left", padx=12)
        ttk.Button(conn, text="STOP", command=self.stop).pack(side="left", padx=4)
        ttk.Label(conn, textvariable=self.status).pack(side="right")

        body = ttk.Frame(self.root, padding=10)
        body.pack(fill="both", expand=True)

        left = ttk.LabelFrame(body, text="Joint and Z controls", padding=10)
        left.pack(side="left", fill="both", expand=True, padx=5)
        self.scale(left, "J1 (degrees)", self.j1, J1_MIN, J1_MAX)
        self.scale(left, "J2 (degrees)", self.j2, J2_MIN, J2_MAX)
        self.scale(left, "Z (mm)", self.z, Z_MIN, Z_MAX)
        ttk.Button(left, text="Move to joint values", command=self.move_joints).pack(pady=8)

        jog = ttk.LabelFrame(left, text="Jog", padding=8)
        jog.pack(fill="x", pady=8)
        ttk.Label(jog, text="Increment").grid(row=0, column=0)
        ttk.Entry(jog, textvariable=self.step, width=8).grid(row=0, column=1)
        for row, (name, var) in enumerate((("J1", self.j1), ("J2", self.j2), ("Z", self.z)), 1):
            ttk.Label(jog, text=name).grid(row=row, column=0)
            ttk.Button(jog, text="−", command=lambda v=var: self.jog(v, -1)).grid(row=row, column=1)
            ttk.Button(jog, text="+", command=lambda v=var: self.jog(v, 1)).grid(row=row, column=2)

        # Gripper controls occupy the previously empty lower-left panel.
        grip = ttk.LabelFrame(left, text="Gripper actuation", padding=8)
        grip.pack(fill="x", pady=(8, 4))
        ttk.Label(grip, text="Servo angle (0–180°)").grid(row=0, column=0, sticky="w")
        ttk.Scale(
            grip, from_=0, to=180, variable=self.gripper_angle,
            orient="horizontal"
        ).grid(row=0, column=1, sticky="ew", padx=8)
        ttk.Label(grip, textvariable=self.gripper_angle, width=5).grid(row=0, column=2)
        ttk.Button(
            grip, text="OPEN", command=lambda: self.command_gripper(90, "OPEN")
        ).grid(row=1, column=0, padx=3, pady=5, sticky="ew")
        ttk.Button(
            grip, text="CLOSE", command=lambda: self.command_gripper(20, "CLOSE")
        ).grid(row=1, column=1, padx=3, pady=5, sticky="ew")
        ttk.Button(
            grip, text="SET ANGLE", command=self.set_gripper_angle
        ).grid(row=1, column=2, padx=3, pady=5, sticky="ew")
        ttk.Label(grip, text="Status:").grid(row=2, column=0, sticky="w")
        ttk.Label(grip, textvariable=self.gripper_status).grid(
            row=2, column=1, columnspan=2, sticky="w"
        )
        grip.columnconfigure(1, weight=1)

        right = ttk.Frame(body)
        right.pack(side="right", fill="both", expand=True, padx=5)
        xy = ttk.LabelFrame(right, text="Cartesian control (IK)", padding=10)
        xy.pack(fill="x")
        ttk.Label(xy, text="X mm").grid(row=0, column=0)
        ttk.Entry(xy, textvariable=self.x, width=10).grid(row=0, column=1)
        ttk.Label(xy, text="Y mm").grid(row=0, column=2)
        ttk.Entry(xy, textvariable=self.y, width=10).grid(row=0, column=3)
        ttk.Label(xy, text="Z mm").grid(row=1, column=0)
        ttk.Entry(xy, textvariable=self.cart_z, width=10).grid(row=1, column=1)
        ttk.Button(xy, text="Calculate IK", command=self.calculate_ik).grid(row=1, column=2, pady=8)
        ttk.Button(xy, text="MOVE XYZ", command=self.move_cartesian).grid(row=1, column=3)
        self.workspace_note = ttk.Label(
            xy, text="Base-centred X/Y (mm) | Folded home: X=94, Y=0 | J2: -156° to +156°"
        )
        self.workspace_note.grid(row=2, column=0, columnspan=4, sticky="w")
        max_reach = maximum_reach_with_j2_limit(L1, L2, max(abs(J2_MIN), abs(J2_MAX)))
        ttk.Label(
            xy, text=f"Approx. axis reach with J2 limits: ±{max_reach:.2f} mm (not 382 mm)"
        ).grid(row=3, column=0, columnspan=4, sticky="w")

        motion = ttk.LabelFrame(right, text="Speed and acceleration (pulses)", padding=10)
        motion.pack(fill="x", pady=8)
        ttk.Label(motion, text="Speed").grid(row=0, column=0)
        ttk.Scale(motion, from_=200, to=4000, variable=self.speed).grid(row=0, column=1, sticky="ew")
        ttk.Label(motion, text="Acceleration").grid(row=1, column=0)
        ttk.Scale(motion, from_=100, to=3000, variable=self.accel).grid(row=1, column=1, sticky="ew")
        motion.columnconfigure(1, weight=1)
        ttk.Button(motion, text="Apply settings", command=self.apply_settings).grid(row=2, column=0, columnspan=2, pady=5)

        prog = ttk.LabelFrame(right, text="Saved positions", padding=8)
        prog.pack(fill="both", expand=True)
        self.listbox = tk.Listbox(prog, height=4)
        self.listbox.pack(fill="both", expand=True)
        buttons = ttk.Frame(prog)
        buttons.pack(fill="x", pady=5)
        ttk.Button(buttons, text="Save", command=self.save).pack(side="left")
        ttk.Button(buttons, text="Move selected", command=self.move_selected).pack(side="left", padx=3)
        ttk.Button(buttons, text="Run sequence", command=self.run_sequence).pack(side="left")
        ttk.Button(buttons, text="Clear", command=self.clear).pack(side="left", padx=3)

        # Two-way serial monitor: displays Arduino RX and permits manual TX commands.
        logf = ttk.LabelFrame(self.root, text="Serial Monitor (Arduino RX / PC TX)", padding=6)
        logf.pack(side="bottom", fill="x", expand=False, padx=10, pady=6)
        log_row = ttk.Frame(logf)
        log_row.pack(fill="x")
        self.log = tk.Text(log_row, height=6, state="disabled", wrap="word")
        log_scroll = ttk.Scrollbar(log_row, orient="vertical", command=self.log.yview)
        self.log.configure(yscrollcommand=log_scroll.set)
        self.log.pack(side="left", fill="both", expand=True)
        log_scroll.pack(side="right", fill="y")

        tx = ttk.Frame(logf)
        tx.pack(fill="x", pady=(5, 0))
        ttk.Label(tx, text="Send:").pack(side="left")
        self.serial_command = tk.StringVar()
        self.serial_entry = ttk.Entry(tx, textvariable=self.serial_command)
        self.serial_entry.pack(side="left", fill="x", expand=True, padx=5)
        self.serial_entry.bind("<Return>", lambda _event: self.send_serial_command())
        ttk.Button(tx, text="Send", command=self.send_serial_command).pack(side="left", padx=2)
        ttk.Button(tx, text="STATUS", command=lambda: self.send_quick_command("STATUS")).pack(side="left", padx=2)
        ttk.Button(tx, text="SWITCHES", command=lambda: self.send_quick_command("SWITCHES")).pack(side="left", padx=2)
        ttk.Button(tx, text="Clear", command=self.clear_serial_log).pack(side="left", padx=2)

    def scale(self, parent, label, var, low, high):
        row = ttk.Frame(parent)
        row.pack(fill="x", pady=8)
        ttk.Label(row, text=label, width=17).pack(side="left")
        ttk.Scale(
            row, from_=low, to=high, variable=var, orient="horizontal",
            command=lambda _value: self.update_xy()
        ).pack(side="left", fill="x", expand=True)
        ttk.Label(row, textvariable=var, width=9).pack(side="left")

    def say(self, msg):
        self.log.configure(state="normal")
        self.log.insert("end", msg + "\n")
        self.log.see("end")
        self.log.configure(state="disabled")

    def send_serial_command(self):
        command = self.serial_command.get().strip()
        if not command:
            return
        if not self.require_link():
            return
        try:
            self.link.send(command)
            self.say(f">> {command}")
            self.serial_command.set("")
        except Exception as error:
            self.say(f"Serial TX error: {error}")

    def send_quick_command(self, command):
        if not self.require_link():
            return
        try:
            self.link.send(command)
            self.say(f">> {command}")
        except Exception as error:
            self.say(f"Serial TX error: {error}")

    def clear_serial_log(self):
        self.log.configure(state="normal")
        self.log.delete("1.0", "end")
        self.log.configure(state="disabled")

    def refresh_ports(self):
        try:
            ports = self.link.ports()
            self.ports["values"] = ports
            if ports and self.port.get() not in ports:
                self.port.set(ports[0])
        except Exception as error:
            self.say(f"Port scan error: {error}")

    def connect(self):
        try:
            if not self.port.get():
                raise RuntimeError("Select the Arduino COM port.")
            self.link.connect(self.port.get())
            self.status.set("Connected: " + self.port.get())
            self.say(f"Connected to {self.port.get()} at 115200 baud.")
            self.say("Reading Arduino startup messages; send STATUS or SWITCHES for diagnostics.")
        except Exception as error:
            messagebox.showerror("Connection", str(error))

    def disconnect(self):
        self.link.disconnect()
        self.status.set("Disconnected")

    def require_link(self):
        if not self.link.connected:
            messagebox.showwarning("Not connected", "Connect to Arduino first.")
            return False
        return True

    def home(self):
        if self.require_link() and messagebox.askyesno(
            "Homing",
            "Clear the work area and keep motor power cutoff ready. Start homing?"
        ):
            self.link.send("HOME")
            self.say("HOME sent.")

    def stop(self):
        if self.link.connected:
            self.link.send("STOP")
            self.say("STOP sent; use physical power cutoff if motion continues.")

    def update_xy(self):
        try:
            x, y = forward_kinematics(self.j1.get(), self.j2.get(), L1, L2)
            self.x.set(f"{x:.2f}")
            self.y.set(f"{y:.2f}")
            self.cart_z.set(f"{self.z.get():.2f}")
        except Exception:
            pass

    def calculate_ik(self):
        try:
            a, b = inverse_kinematics(
                float(self.x.get()), float(self.y.get()), L1, L2, ELBOW_RIGHT
            )
            if not J1_MIN <= a <= J1_MAX or not J2_MIN <= b <= J2_MAX:
                raise ValueError(
                    f"Solution outside GUI limits: J1={a:.2f}°, J2={b:.2f}°"
                )
            self.j1.set(a)
            self.j2.set(b)
            self.say(f"IK: J1={a:.2f}, J2={b:.2f}")
            return True
        except Exception as error:
            messagebox.showerror("IK error", str(error))
            return False

    def target(self, values=None):
        if not self.require_link():
            return False
        a, b, z = values if values is not None else (
            self.j1.get(), self.j2.get(), self.z.get()
        )
        if not (J1_MIN <= a <= J1_MAX and J2_MIN <= b <= J2_MAX and Z_MIN <= z <= Z_MAX):
            messagebox.showerror("Limits", "Target exceeds configured GUI limits.")
            return False
        p = angles_to_pulses(a, b, z)
        self.link.send(f"P {p[0]} {p[1]} {p[2]}")
        self.say(f"Target sent: J1={a:.1f}, J2={b:.1f}, Z={z:.1f} mm")
        return True

    def move_joints(self):
        self.target()

    def move_cartesian(self):
        try:
            target_z = float(self.cart_z.get())
            if not Z_MIN <= target_z <= Z_MAX:
                raise ValueError(f"Z must be between {Z_MIN:.0f} and {Z_MAX:.0f} mm.")
            if self.calculate_ik():
                self.z.set(target_z)
                self.target()
        except ValueError as error:
            messagebox.showerror("Cartesian target", str(error))

    def jog(self, var, direction):
        try:
            increment = float(self.step.get())
            if increment <= 0:
                raise ValueError("Increment must be greater than zero.")
            value = var.get() + increment * direction
            if var is self.j1:
                value = max(J1_MIN, min(J1_MAX, value))
            elif var is self.j2:
                value = max(J2_MIN, min(J2_MAX, value))
            else:
                value = max(Z_MIN, min(Z_MAX, value))
            var.set(value)
            self.move_joints()
        except ValueError as error:
            messagebox.showerror("Jog", str(error))

    def command_gripper(self, angle, label=None):
        if not self.require_link():
            return
        angle = max(0, min(180, int(angle)))
        try:
            self.link.send(f"G {angle}")
            self.gripper_angle.set(angle)
            self.gripper_status.set(f"{label or 'Set'} command sent ({angle}°)")
            self.say(f"Gripper command sent: {angle}°")
        except Exception as error:
            self.say(f"Gripper TX error: {error}")
            messagebox.showerror("Gripper", str(error))

    def set_gripper_angle(self):
        self.command_gripper(self.gripper_angle.get())

    def apply_settings(self):
        if self.require_link():
            self.link.send(f"S {int(self.speed.get())} {int(self.accel.get())}")

    def save(self):
        self.saved.add(self.j1.get(), self.j2.get(), self.z.get())
        self.refresh_saved()

    def refresh_saved(self):
        self.listbox.delete(0, "end")
        for i, p in enumerate(self.saved.items, 1):
            self.listbox.insert(
                "end", f"{i}: J1={p[0]:.1f}, J2={p[1]:.1f}, Z={p[2]:.1f}"
            )

    def move_selected(self):
        selection = self.listbox.curselection()
        if selection:
            self.target(self.saved.items[selection[0]])

    def run_sequence(self):
        if not self.require_link() or not self.saved.items:
            return
        if messagebox.askyesno("Run sequence", f"Send {len(self.saved.items)} saved targets in order?"):
            for p in self.saved.items:
                if not self.target(p):
                    break
                self.root.update_idletasks()

    def clear(self):
        self.saved.items.clear()
        self.refresh_saved()

    def poll(self):
        try:
            if self.link.connected:
                for line in self.link.read_lines():
                    self.say("Arduino: " + line)
                    if line.strip() == "STATUS: HOMED":
                        self.j1.set(0.0)
                        self.j2.set(0.0)
                        self.z.set(0.0)
                        # Cartesian coordinates are base-centred. The folded
                        # mechanical home is (L1-L2, 0), not (0, 0).
                        self.x.set(f"{L1 - L2:.2f}")
                        self.y.set("0.00")
                        self.cart_z.set("0.00")
                        self.say(f"Homed. Base-centred position: X={L1-L2:.0f}, Y=0, Z=0 mm.")
        except Exception as error:
            self.say(f"Serial read error: {error}")
        if self.root.winfo_exists():
            self.root.after(100, self.poll)

    def close_window(self):
        try:
            self.link.disconnect()
        except Exception:
            pass
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = App(root)
    root.mainloop()
