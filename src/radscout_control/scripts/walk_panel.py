#!/usr/bin/env python3
"""Small companion operator panel for Gazebo, driven by ROS 2 telemetry."""
import json
import math
import sys
import tkinter as tk
from tkinter import ttk
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from operator_core import SPEEDS, speed_slider_target


class PanelNode(Node):
    def __init__(self):
        super().__init__("radscout_walk_panel")
        self.data={}
        self.create_subscription(String,"/radscout/walk/telemetry",self.telemetry,10)
        self.run=self.create_client(Trigger,"/radscout/walk/run")
        self.stop=self.create_client(Trigger,"/radscout/walk/stop")
        self.speed_clients={s:self.create_client(Trigger,f"/radscout/walk/speed/{s}") for s in SPEEDS}

    def telemetry(self,msg):
        try:
            self.data=json.loads(msg.data)
        except ValueError:
            pass


def main():
    rclpy.init()
    node=PanelNode()
    try:
        root=tk.Tk()
    except tk.TclError as exc:
        print(f"Operator panel unavailable: {exc}",file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        return 1
    root.title("RadScout | Walking control")
    root.geometry("690x690")
    root.minsize(600,610)
    root.configure(bg="#101820")
    styles=ttk.Style()
    styles.theme_use("clam")
    styles.configure("TFrame",background="#101820")
    styles.configure("TLabel",background="#101820",foreground="#dce4e8",font=("DejaVu Sans",11))
    styles.configure("Heading.TLabel",font=("DejaVu Sans",18,"bold"),foreground="#f3f7f8")
    styles.configure("Value.TLabel",font=("DejaVu Sans",24,"bold"),foreground="#66ddcb")
    styles.configure("TButton",font=("DejaVu Sans",11,"bold"),padding=10)
    outer=ttk.Frame(root,padding=18)
    outer.pack(fill="both",expand=True)
    ttk.Label(outer,text="RadScout walking control",style="Heading.TLabel").pack(anchor="w")
    status=tk.StringVar(value="Waiting for simulator...")
    ttk.Label(outer,textvariable=status,wraplength=520).pack(anchor="w",pady=(5,12))
    stats=ttk.Frame(outer)
    stats.pack(fill="x")
    distance=tk.StringVar(value="—")
    drift=tk.StringVar(value="—")
    cycles=tk.StringVar(value="—")
    metric_titles=[tk.StringVar(value=x) for x in ("Forward travel","Lateral drift","Cycles completed")]
    for title,value in zip(metric_titles,(distance,drift,cycles)):
        box=ttk.Frame(stats)
        box.pack(side="left",fill="x",expand=True)
        ttk.Label(box,textvariable=title).pack(anchor="w")
        ttk.Label(box,textvariable=value,style="Value.TLabel").pack(anchor="w")
    profile_text=tk.StringVar(value="Stride and target: waiting for simulator")
    ttk.Label(outer,textvariable=profile_text).pack(anchor="w",pady=(6,0))
    native=tk.StringVar(value="Gazebo world travel: — (verified at cycle boundaries)")
    ttk.Label(outer,textvariable=native).pack(anchor="w",pady=(8,0))
    speed_row=ttk.Frame(outer)
    speed_row.pack(fill="x",pady=(10,0))
    ttk.Label(speed_row,text="Gait speed").pack(anchor="w")
    slider_value=tk.IntVar(value=1)
    dragging=[False]
    speed_slider=tk.Scale(speed_row,from_=0,to=len(SPEEDS)-1,resolution=1,
                          orient="horizontal",variable=slider_value,showvalue=False,
                          length=420,sliderlength=28,width=12,highlightthickness=0,
                          bg="#101820",fg="#dce4e8",troughcolor="#43545e",
                          activebackground="#66ddcb",relief="flat",borderwidth=0,
                          state="disabled",takefocus=True)
    speed_slider.pack(fill="x",pady=(2,0))
    slider_labels=ttk.Frame(speed_row)
    slider_labels.pack(fill="x",padx=7)
    for i,name in enumerate(SPEEDS):
        slider_labels.columnconfigure(i,weight=1,uniform="speed")
        ttk.Label(slider_labels,text=name.capitalize()).grid(row=0,column=i,sticky=("w","", "e")[i])
    speed_detail=tk.StringVar(value="Choose speed when ready or stopped.")
    ttk.Label(outer,textvariable=speed_detail).pack(anchor="w",pady=(5,0))
    timing_text=tk.StringVar(value="Verified average velocity: —  |  Active time: —")
    ttk.Label(outer,textvariable=timing_text).pack(anchor="w",pady=(5,0))
    plot=tk.Canvas(outer,bg="#1c2933",highlightthickness=1,highlightbackground="#43545e",height=255)
    plot.pack(fill="both",expand=True,pady=14)
    controls=ttk.Frame(outer)
    controls.pack(fill="x")
    feedback=tk.StringVar(value="")
    pending=[None]
    def request(client):
        if pending[0] is not None or not client.service_is_ready():
            return
        pending[0]=client.call_async(Trigger.Request())
        feedback.set("Sending command…")
    def begin_adjust(_event):
        if str(speed_slider.cget("state"))=="normal":
            dragging[0]=True

    def commit_speed(_event):
        # Request once on drag/key release. Programmatic telemetry sync
        # only updates the IntVar; it never sends a service call.
        dragging[0]=False
        target=speed_slider_target(slider_value.get(),node.data.get("state"),
                                   node.data.get("speed"),pending[0] is not None)
        if target is not None:
            request(node.speed_clients[target])

    def cancel_adjust(_event):
        dragging[0]=False

    speed_slider.bind("<ButtonPress-1>",begin_adjust,add="+")
    speed_slider.bind("<ButtonRelease-1>",commit_speed,add="+")
    speed_slider.bind("<KeyPress>",begin_adjust,add="+")
    speed_slider.bind("<KeyRelease>",commit_speed,add="+")
    speed_slider.bind("<FocusOut>",cancel_adjust,add="+")
    run=ttk.Button(controls,text="▶  Run",command=lambda:request(node.run),state="disabled")
    stop=ttk.Button(controls,text="■  Stop at cycle end",command=lambda:request(node.stop),state="disabled")
    run.pack(side="left",fill="x",expand=True,padx=(0,5))
    stop.pack(side="left",fill="x",expand=True,padx=(5,0))
    ttk.Label(outer,textvariable=feedback,wraplength=520).pack(anchor="w",pady=(8,0))
    def draw(data):
        plot.delete("all")
        w,h=max(plot.winfo_width(),1),max(plot.winfo_height(),1)
        left,right,top,bottom=42,w-20,20,h-38
        motion=data.get("motion","forward")
        if motion in ("left","right"):
            span=.20
            scale=min(right-left,bottom-top)/(2*span)
            cx,cy=(left+right)/2,(top+bottom)/2
            def pt(x,y):
                return cx+x*scale,cy-y*scale
            for tick in (-.15,-.10,-.05,0,.05,.10,.15):
                plot.create_line(*pt(tick,-span),*pt(tick,span),fill="#344550")
                plot.create_line(*pt(-span,tick),*pt(span,tick),fill="#344550")
            def ray(origin,angle,color,label):
                r=math.radians(angle)
                end=(origin[0]+.14*math.cos(r),origin[1]+.14*math.sin(r))
                plot.create_line(*pt(*origin),*pt(*end),fill=color,width=2,arrow="last")
                plot.create_text(*pt(*end),text=label,anchor="s",fill=color,font=("DejaVu Sans",9,"bold"))
            ray((0.,0.),0.,"#f5aa48","START")
            ray((0.,0.),data.get("heading_target_deg",0.),"#66ddcb","GOAL")
            path=data.get("path",[])
            if len(path)>1:
                plot.create_line(*[c for p in path for c in pt(*p)],fill="#8cabc0",width=2)
            if path and data.get("heading_deg") is not None:
                ray(path[-1],data["heading_deg"],"#f3f7f8","BODY")
            plot.create_text((left+right)/2,h-9,text="Top-down heading and body-centre path • world +X to right",fill="#b8cad4",font=("DejaVu Sans",9))
            return
        target=data.get("target_m",.25)
        xlo,xhi=-.10,target+(.24 if target>=1. else .12)
        ylo,yhi=-.13,.13
        def point(x,y):
            return left+(x-xlo)/(xhi-xlo)*(right-left),bottom-(y-ylo)/(yhi-ylo)*(bottom-top)
        tick=.20 if target>=1. else .10 if target>.30 else .05
        for i in range(-1 if tick<=.10 else 0,round(target/tick)+2):
            x=i*tick
            a,b=point(x,ylo),point(x,yhi)
            plot.create_line(*a,*b,fill="#344550")
            plot.create_text(a[0],bottom+15,text=f"{x*100:.0f}",fill="#b8cad4",font=("DejaVu Sans",9))
        for y in (-.10,0,.10):
            a,b=point(xlo,y),point(xhi,y)
            plot.create_line(*a,*b,fill="#344550")
            plot.create_text(left-18,a[1],text=f"{y*100:+.0f}",fill="#b8cad4",font=("DejaVu Sans",9))
        for x,color,label in ((0,"#f5aa48","START"),(target,"#66ddcb","GOAL")):
            a,b=point(x,ylo),point(x,yhi)
            plot.create_line(*a,*b,fill=color,dash=(4,4),width=2)
            plot.create_text(a[0],top+9,text=label,fill=color,font=("DejaVu Sans",9,"bold"))
        path=data.get("path",[])
        if motion=="reverse":
            path=[(-x,y) for x,y in path]
        if len(path)>1:
            coords=[z for p in path for z in point(*p)]
            plot.create_line(*coords,fill="#66ddcb",width=2)
        if path:
            x,y=point(*path[-1])
            plot.create_oval(x-4,y-4,x+4,y+4,fill="#f3f7f8",outline="")
        plot.create_text((left+right)/2,h-9,text=f"{'Reverse' if motion=='reverse' else 'Forward'} displacement (cm) • top-down measured path",fill="#b8cad4",font=("DejaVu Sans",9))
    def update():
        rclpy.spin_once(node,timeout_sec=0.)
        d=node.data
        if d:
            state=d.get("state","")
            selected=d.get("speed","normal")
            can_adjust=(state in ("READY","STOPPED") and pending[0] is None
                        and all(c.service_is_ready() for c in node.speed_clients.values()))
            speed_slider.configure(state="normal" if can_adjust else "disabled")
            if not can_adjust:
                dragging[0]=False
            if not dragging[0] and pending[0] is None and selected in SPEEDS:
                slider_value.set(SPEEDS.index(selected))
            info=d.get("speed_plan",{})
            if "planned_cycle_s" in info:
                speed_detail.set(f"{selected.capitalize()} · {info['planned_cycle_s']:.1f} s planned per cycle (adjust while ready or stopped)")
            motion=d.get("motion","forward")
            turning=motion in ("left","right")
            avg=d.get("verified_avg_degps" if turning else "verified_avg_mps")
            if avg is not None:
                units="deg/s" if turning else "m/s"
                timing_text.set(f"Verified avg: {avg:.4f} {units}  |  Active: {d['active_sim_s']:.1f} s sim / {d['active_wall_s']:.1f} s wall")
            if turning:
                metric_titles[0].set("Heading change")
                metric_titles[1].set("Centre offset")
                profile_text.set(f"{motion.capitalize()} turn | Target: {d.get('heading_target_deg',0.):+.0f}°")
                angle=d.get("heading_deg")
                distance.set(f"{angle:+.1f}°" if angle is not None else "—")
                x,y=d.get("forward_m"),d.get("lateral_m")
                drift.set(f"{math.hypot(x,y)*1000:.1f} mm" if x is not None and y is not None else "—")
            else:
                metric_titles[0].set("Reverse travel" if motion=="reverse" else "Forward travel")
                metric_titles[1].set("Lateral drift")
                profile_text.set(f"{d.get('profile','short').capitalize()} stride: {d.get('stride_m',.03)*100:.0f} cm | Course: {d.get('target_m',.25)*100:.0f} cm")
                x,y=d.get("forward_m"),d.get("lateral_m")
                distance.set(f"{x*100:.1f} cm" if x is not None else "—")
                drift.set(f"{y*1000:+.1f} mm" if y is not None else "—")
            status.set(f"{state} — {d.get('detail','')}")
            cycles.set(f"{d.get('completed',0)} / {d.get('limit',8)}")
            measured=d.get("native_travel_m")
            world_text=f"Gazebo world travel: {measured*100:.1f} cm (last verified)" if measured is not None else "Gazebo world travel: —"
            if turning:
                yaw=d.get("native_heading_deg")
                world_text=f"Gazebo world heading change: {yaw:+.1f}° (last verified)" if yaw is not None else "Gazebo world heading change: —"
            native.set(f"{world_text} | Scene: {d.get('scene_status','not checked')}")
            if d.get("pose_stale"):
                status.set(status.get()+" — last measurements retained")
            run.configure(text="▶  Resume" if state=="STOPPED" else "▶  Run",
                          state="normal" if state in ("READY","STOPPED") and pending[0] is None and node.run.service_is_ready() else "disabled")
            stop.configure(state="normal" if state=="RUNNING" and node.stop.service_is_ready() else "disabled")
            draw(d)
        if pending[0] is not None and pending[0].done():
            try:
                feedback.set(pending[0].result().message)
            except RuntimeError as exc:
                feedback.set(str(exc))
            pending[0]=None
        root.after(100,update)
    def close():
        # Closing the panel alone is not a stop command. Request Stop while running.
        if node.data.get("state")=="RUNNING" and node.stop.service_is_ready():
            f=node.stop.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node,f,timeout_sec=1.)
        root.destroy()
    root.protocol("WM_DELETE_WINDOW",close)
    root.after(100,update)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__=="__main__":
    raise SystemExit(main())
