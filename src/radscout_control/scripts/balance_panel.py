#!/usr/bin/env python3
"""Read-only balance status panel. Does not publish motion commands."""
import json
import math
import time
import tkinter as tk
from tkinter import ttk
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

TOPIC="/radscout/balance/status"


class Panel(Node):
    def __init__(self):
        super().__init__("radscout_balance_panel")
        self.data=None
        self.received=0.
        self.sub=self.create_subscription(String,TOPIC,self.update,10)

    def update(self,msg):
        try:
            self.data=json.loads(msg.data)
            self.received=time.monotonic()
        except ValueError:
            self.data=None


def main():
    rclpy.init()
    node=Panel()
    root=tk.Tk()
    root.title("RadScout | Posture feedback")
    root.geometry("690x465");root.minsize(595,425)
    bg="#101820";teal="#64d9c7"
    root.configure(bg=bg)
    style=ttk.Style(root);style.theme_use("clam")
    style.configure("TFrame",background=bg)
    style.configure("TLabel",background=bg,foreground="#e0e8ec",font=("DejaVu Sans",11))
    style.configure("Title.TLabel",font=("DejaVu Sans",18,"bold"))
    style.configure("Value.TLabel",foreground=teal,font=("DejaVu Sans",24,"bold"))
    outer=ttk.Frame(root,padding=20);outer.pack(fill="both",expand=True)
    ttk.Label(outer,text="RadScout posture feedback",style="Title.TLabel").pack(anchor="w")
    state=tk.StringVar(value="Waiting for explicit balance test")
    ttk.Label(outer,textvariable=state,wraplength=610).pack(anchor="w",pady=(6,15))
    metrics=ttk.Frame(outer);metrics.pack(fill="x")
    variables=[]
    for title in ("Measured roll","Measured pitch","Body height"):
        f=ttk.Frame(metrics);f.pack(side="left",fill="x",expand=True)
        ttk.Label(f,text=title).pack(anchor="w")
        v=tk.StringVar(value="—");variables.append(v)
        ttk.Label(f,textvariable=v,style="Value.TLabel").pack(anchor="w")
    chart=tk.Canvas(outer,height=125,bg="#1c2933",highlightthickness=1,highlightbackground="#43545e")
    chart.pack(fill="both",expand=True,pady=15)
    foot=tk.StringVar(value="Contact evidence: waiting")
    command=tk.StringVar(value="Commanded roll/pitch: —")
    freshness=tk.StringVar(value="No status stream")
    for v in (command,foot,freshness):
        ttk.Label(outer,textvariable=v,wraplength=610).pack(anchor="w")
    ttk.Label(outer,text="Read-only · four-foot stationary simulation test").pack(anchor="w",pady=(8,0))

    def refresh():
        if not rclpy.ok():root.destroy();return
        rclpy.spin_once(node,timeout_sec=0.)
        data=node.data or {}
        live=data.get("live")
        fresh=bool(data) and time.monotonic()-node.received<=1.5
        state.set(data.get("phase","Waiting for explicit balance test"))
        chart.delete("all")
        width=max(1,chart.winfo_width());height=max(1,chart.winfo_height())
        command.set("Commanded roll/pitch: "+ " / ".join(f"{math.degrees(a):+.2f}°" for a in data["command_rad"]) if data.get("command_rad") else "Commanded roll/pitch: —")
        evidence=data.get("contact_last")
        foot.set(f"Last verified contacts: {len(evidence['feet'])}/4 · {data.get('contact_source')}" if evidence else "Contact evidence: waiting")
        if not fresh or not live:
            last=data.get("sample")
            if last and last.get("imu_rpy") and last.get("xyz"):
                r,p,_=last["imu_rpy"];z=last["xyz"][2]
                for v,val in zip(variables,(f"{math.degrees(r):+.2f}°",f"{math.degrees(p):+.2f}°",f"{z:.3f} m")):v.set(val)
                freshness.set("LAST VERIFIED measurement — live telemetry ended")
            else:
                for v in variables:v.set("—")
                freshness.set("Last status only — no live measurement" if data else "No status stream")
        else:
            r,p,_=live["rpy"];z=live["xyz"][2]
            for v,val in zip(variables,(f"{math.degrees(r):+.2f}°",f"{math.degrees(p):+.2f}°",f"{z:.3f} m")):v.set(val)
            freshness.set(f"Live IMU · angular rate {math.hypot(*live['gyro']):.3f} rad/s")
            for i,(label,value) in enumerate((("ROLL",r),("PITCH",p))):
                y=height*(.29+.44*i);cx=width*.54;half=width*.35
                chart.create_text(12,y,text=label,anchor="w",fill="#dce4e8")
                chart.create_line(cx-half,y,cx+half,y,fill="#647783",width=2)
                chart.create_line(cx,y-12,cx,y+12,fill="#e6eef2",width=2)
                end=cx+max(-1.,min(1.,value/.16))*half
                chart.create_line(cx,y,end,y,fill=teal,width=6)
                chart.create_oval(end-4,y-4,end+4,y+4,fill=teal,outline="")
        root.after(100,refresh)
    root.after(100,refresh)
    try:root.mainloop()
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=="__main__":main()
