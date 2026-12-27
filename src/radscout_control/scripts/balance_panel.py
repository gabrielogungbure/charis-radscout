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
    heading=tk.StringVar(value="RadScout posture feedback")
    ttk.Label(outer,textvariable=heading,style="Title.TLabel").pack(anchor="w")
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
    scope=tk.StringVar(value="Read-only · simulation test")
    ttk.Label(outer,textvariable=scope).pack(anchor="w",pady=(8,0))

    def refresh():
        if not rclpy.ok():root.destroy();return
        rclpy.spin_once(node,timeout_sec=0.)
        data=node.data or {}
        live=data.get("live")
        fresh=bool(data) and time.monotonic()-node.received<=1.5
        state.set(data.get("phase","Waiting for explicit balance test"))
        dynamic=data.get("scope")=="dynamic"
        wide=data.get("scope")=="diagonal_wide"
        fast=data.get("scope")=="diagonal_fast" or wide
        repeated=data.get("scope")=="diagonal_repeated" or fast
        forward=data.get("scope")=="diagonal_forward" or repeated
        diagonal=data.get("scope")=="diagonal" or forward
        heading.set("RadScout dynamic gait" if dynamic else "RadScout wider diagonal walk" if wide else "RadScout faster diagonal walk" if fast else "RadScout repeated diagonal walk" if repeated else "RadScout forward diagonal step" if forward else "RadScout diagonal support" if diagonal else "RadScout posture feedback")
        root.title("RadScout | Dynamic gait" if dynamic else "RadScout | Diagonal support" if diagonal else "RadScout | Posture feedback")
        scope.set("Read-only · wider diagonal stride" if wide else "Read-only · faster four-foot recovery" if fast else "Read-only · three forward diagonal cycles" if repeated else "Read-only · one forward diagonal cycle" if forward else "Read-only · unsupported diagonal lift trial" if diagonal else "Read-only · four-foot stationary simulation test")
        chart.delete("all")
        width=max(1,chart.winfo_width());height=max(1,chart.winfo_height())
        xyz=((live if fresh else None) or data.get("sample") or {}).get("xyz")
        goal=75 if wide else 60 if repeated else 20
        command.set((f"World X: {xyz[0]*1000:+.1f} mm · planned travel: {goal} mm" if xyz else f"Planned travel: {goal} mm") if forward else "Stationary paired lift · no forward target" if diagonal else (
            "Commanded roll/pitch: "+ " / ".join(f"{math.degrees(a):+.2f}°" for a in data["command_rad"]) if data.get("command_rad") else "Commanded roll/pitch: —"))
        timing=data.get("walk_metrics") or {}
        if repeated and timing:
            speed=timing.get("verified_avg_forward_mps")
            stat=f"Cycles: {timing['completed_cycles']}/{timing['total_cycles']} · {timing['active_sim_s']:.1f} sim s"
            if speed is not None:stat+=f" · {speed*1000:.2f} mm/s"
            scope.set(stat+" · "+("25 mm stride" if wide else "faster recovery" if fast else "standard transfers"))
        if dynamic and timing:
            rate=timing.get("verified_avg_forward_mps")
            live_rate=timing.get("streamed_forward_mps")
            command.set(f"Travel: {timing.get('forward_m',0.)*100:.1f} cm · target {timing.get('target_mps',.055)*100:.1f} cm/s")
            scope.set(f"Cycles: {timing['completed_cycles']}/{timing['total_cycles']} · {timing['active_sim_s']:.1f} sim s · "+
                      (f"Verified average: {rate*100:.2f} cm/s" if rate is not None else f"Streamed average: {(live_rate or 0.)*100:.2f} cm/s"))
        evidence=data.get("contact_last")
        foot.set(f"Last verified contacts: {', '.join(l.upper() for l in evidence['feet'])} · {data.get('contact_source')}" if evidence else "Contact evidence: waiting")
        attitude=None
        if not fresh or not live:
            last=data.get("sample")
            if last and last.get("imu_rpy") and last.get("xyz"):
                r,p,_=last["imu_rpy"];z=last["xyz"][2]
                attitude=(r,p)
                for v,val in zip(variables,(f"{math.degrees(r):+.2f}°",f"{math.degrees(p):+.2f}°",f"{z:.3f} m")):v.set(val)
                freshness.set("LAST VERIFIED measurement — live telemetry ended")
            else:
                for v in variables:v.set("—")
                freshness.set("Last status only — no live measurement" if data else "No status stream")
        else:
            r,p,_=live["rpy"];z=live["xyz"][2]
            attitude=(r,p)
            for v,val in zip(variables,(f"{math.degrees(r):+.2f}°",f"{math.degrees(p):+.2f}°",f"{z:.3f} m")):v.set(val)
            freshness.set(f"Live IMU · angular rate {math.hypot(*live['gyro']):.3f} rad/s")
        if attitude is not None:
            for i,(label,value) in enumerate(zip(("ROLL","PITCH"),attitude)):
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
