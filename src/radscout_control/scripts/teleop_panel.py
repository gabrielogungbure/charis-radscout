#!/usr/bin/env python3
"""Keyboard and hold-to-drive pointer controls, plus live Gazebo telemetry."""
import json
import math
import time
import tkinter as tk
from tkinter import ttk
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger
from operator_core import SPEEDS
from teleop_core import encode, ARENA_RADIUS_M, KEYS, held_direction

class Panel(Node):
    def __init__(self,dynamic=False):
        super().__init__("radscout_dynamic_panel" if dynamic else "radscout_teleop_panel")
        self.dynamic=dynamic
        if dynamic:
            from dynamic_drive_core import encode as dynamic_encode, CMD_TOPIC, PREFIX
            self.encode=dynamic_encode
            command_topic=CMD_TOPIC;prefix=PREFIX
        else:
            self.encode=encode;command_topic="/cmd_vel";prefix="/radscout/teleop"
        self.last_direction=None
        self.last_panel_state=None
        self.data={}
        self.receipt=0.
        self.pub=self.create_publisher(Twist,command_topic,1)
        self.sub=self.create_subscription(String,prefix+"/telemetry",self.on_data,1 if dynamic else 10)
        self.enable=self.create_client(Trigger,prefix+"/enable")
        self.stop=self.create_client(Trigger,prefix+"/stop")
    def on_data(self,msg):
        try:
            data=json.loads(msg.data)
            if isinstance(data,dict):
                self.data=data
                self.receipt=time.monotonic()
        except ValueError:
            pass
    def send(self,direction=None,speed="normal"):
        if self.dynamic and direction!=self.last_direction:
            print(f"Drive request: {direction or 'neutral'} ({speed})",flush=True)
            self.last_direction=direction
        values=self.encode(direction,speed)
        msg=Twist()
        msg.linear.x=values[0];msg.angular.z=values[5]
        self.pub.publish(msg)

def main(dynamic=False):
    if dynamic:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    else:rclpy.init()
    node=Panel(dynamic)
    root=tk.Tk()
    root.title("RadScout | Dynamic drive" if dynamic else "RadScout | Teleoperation")
    root.geometry("785x795")
    root.minsize(680,660)
    bg="#101820"; surface="#1c2933"; teal="#66ddcb"
    root.configure(bg=bg)
    style=ttk.Style();style.theme_use("clam")
    style.configure("TFrame",background=bg)
    style.configure("TLabel",background=bg,foreground="#dce4e8",font=("DejaVu Sans",11))
    style.configure("Head.TLabel",foreground="#f3f7f8",font=("DejaVu Sans",18,"bold"))
    style.configure("Metric.TLabel",foreground=teal,font=("DejaVu Sans",19,"bold"))
    style.configure("TButton",padding=8,font=("DejaVu Sans",11,"bold"))
    outer=ttk.Frame(root,padding=16);outer.pack(fill="both",expand=True)
    title=tk.StringVar(value="RadScout dynamic drive" if dynamic else "RadScout teleoperation")
    ttk.Label(outer,textvariable=title,style="Head.TLabel").pack(anchor="w")
    state=tk.StringVar(value="Waiting for simulator")
    ttk.Label(outer,textvariable=state,wraplength=680).pack(anchor="w",pady=(4,8))
    stats=ttk.Frame(outer);stats.pack(fill="x")
    xyz=tk.StringVar(value="—");heading=tk.StringVar(value="—");cycles=tk.StringVar(value="0")
    for title,var in (("World X / Y",xyz),("Heading",heading),("Cycles",cycles)):
        frame=ttk.Frame(stats);frame.pack(side="left",fill="x",expand=True)
        ttk.Label(frame,text=title).pack(anchor="w")
        ttk.Label(frame,textvariable=var,style="Metric.TLabel").pack(anchor="w")
    adaptive_frame=ttk.Frame(outer)
    attitude=tk.StringVar(value="")
    contacts=tk.StringVar(value="")
    feedback=tk.StringVar(value="")
    ttk.Label(adaptive_frame,textvariable=attitude,foreground=teal,wraplength=730).pack(anchor="w")
    ttk.Label(adaptive_frame,textvariable=contacts,wraplength=730).pack(anchor="w")
    ttk.Label(adaptive_frame,textvariable=feedback,wraplength=730).pack(anchor="w")
    adaptive_visible=[False]
    survey_frame=ttk.Frame(outer)
    survey_line=tk.StringVar(value="Waiting for verified survey endpoints")
    survey_log=tk.StringVar(value="")
    ttk.Label(survey_frame,textvariable=survey_line,foreground=teal,wraplength=720).pack(anchor="w")
    ttk.Label(survey_frame,textvariable=survey_log,wraplength=720).pack(anchor="w")
    survey_visible=[False]
    body=ttk.Frame(outer);body.pack(fill="both",expand=True,pady=10)
    drive=ttk.Frame(body);drive.pack(side="left",fill="y",padx=(0,12))
    ttk.Label(drive,text="Drive controls · speed").pack(anchor="w")
    speed=tk.IntVar(value=1)
    slider=tk.Scale(drive,from_=0,to=2,resolution=1,orient="horizontal",variable=speed,showvalue=False,
        length=216,sliderlength=26,width=11,highlightthickness=0,bg=bg,fg="#dce4e8",troughcolor="#43545e",
        activebackground=teal,relief="flat",borderwidth=0)
    slider.pack(fill="x",pady=(4,0))
    speed_label=tk.StringVar(value="Normal")
    ttk.Label(drive,textvariable=speed_label).pack(anchor="center",pady=(0,6))
    enable=ttk.Button(drive,text="Enable drive")
    enable.pack(fill="x",pady=(0,6))
    grid=ttk.Frame(drive);grid.pack(fill="x")
    for i in range(3):
        grid.columnconfigure(i,weight=1,uniform="direction")
    pressed={}
    release_jobs={}
    blocked=set()
    allowed=[False]
    pointer=[None]
    active_buttons=[]
    pending=[None]
    def direction():
        return held_direction(pressed, blocked, pointer[0])
    def clear():
        blocked.update(pressed)
        pointer[0]=None
        node.send()
    def stop():
        clear()
        if node.stop.service_is_ready():
            node.stop.call_async(Trigger.Request())
    def do_enable():
        if node.enable.service_is_ready() and pending[0] is None:
            clear()
            pending[0]=node.enable.call_async(Trigger.Request())
    enable.configure(command=do_enable)
    def pointer_down(event,motion):
        if str(event.widget.cget("state"))=="disabled":return "break"
        pointer[0]=motion
        return "break"
    def pointer_up(event):
        pointer[0]=None
        if not pressed:node.send()
        return "break"
    for text,motion,row,col in (("W ▲","forward",0,1),("A ◀","left",1,0),("S ▼","reverse",1,1),("D ▶","right",1,2)):
        b=ttk.Button(grid,text=text,width=5)
        b.grid(row=row,column=col,padx=2,pady=2,sticky="ew")
        b.bind("<ButtonPress-1>",lambda e,m=motion:pointer_down(e,m))
        b.bind("<ButtonRelease-1>",pointer_up)
        b.bind("<Leave>",lambda e:pointer_up(e) if pointer[0] else None)
        active_buttons.append(b)
    ttk.Button(drive,text="STOP  •  SPACE",command=stop).pack(fill="x",pady=(8,4))
    ttk.Label(drive,text=("Hold WASD or arrow keys.\nCombine forward/reverse + turn for curves.\nRelease all to decelerate; wait for stable standing." if dynamic else "Hold WASD or arrow keys.\nCombine forward/reverse + turn for curves.\nRelease all to stop at cycle end."),
              wraplength=218,justify="left").pack(anchor="w",pady=5)
    path=tk.Canvas(body,bg=surface,highlightthickness=1,highlightbackground="#43545e",width=370,height=340)
    path.pack(side="right",fill="both",expand=True)
    metric=tk.StringVar(value="Native Gazebo verification: waiting")
    ttk.Label(outer,textvariable=metric,wraplength=680).pack(anchor="w")
    ttk.Label(outer,text="Simulation only · Commands are bounded gait requests, not exact velocity tracking.",
              wraplength=680).pack(anchor="w",pady=(4,0))
    def key_down(e):
        k=e.keysym.lower()
        if k=="space":
            stop();return "break"
        if k in KEYS:
            first=k not in pressed
            if dynamic and first:
                print(f"Drive key pressed: {k}; allowed={allowed[0]}; state={node.data.get('state')}; focus={root.focus_get()}",flush=True)
            if k in release_jobs:
                root.after_cancel(release_jobs.pop(k))
            pressed[k]=KEYS[k]
            if not allowed[0]:
                blocked.add(k)
            elif dynamic and k not in blocked:
                # Publish on input immediately as well as at the periodic
                # heartbeat; don't depend on a redraw to initiate movement.
                node.send(direction(),SPEEDS[speed.get()])
            return "break"
    def key_up(e):
        k=e.keysym.lower()
        if k in KEYS:
            if k in release_jobs:root.after_cancel(release_jobs.pop(k))
            def release():
                if dynamic:print(f"Drive key released: {k}",flush=True)
                release_jobs.pop(k,None);pressed.pop(k,None);blocked.discard(k)
                if not pressed and not pointer[0]:node.send()
            # X11 autorepeat sends adjacent release/press pairs.
            release_jobs[k]=root.after(75,release)
            return "break"
    # Intercept direction and stop keys before widget bindings, so Space
    # cannot activate a focused Enable button or change a focused slider;
    # arrows must drive the robot instead of changing the slider.
    root.bind_class("DriveKeys","<KeyPress>",key_down)
    root.bind_class("DriveKeys","<KeyRelease>",key_up)
    def install_keys(widget):
        widget.bindtags(("DriveKeys",)+widget.bindtags())
        for child in widget.winfo_children():install_keys(child)
    install_keys(root)
    def check_focus():
        if root.focus_get() is None:
            if dynamic and pressed:print("Drive keys cleared on focus loss",flush=True)
            clear()
    root.bind("<FocusOut>",lambda e:root.after_idle(check_focus))
    root.bind("<Unmap>",lambda e:clear() if e.widget==root else None)
    def draw(d):
        path.delete("all")
        w,h=path.winfo_width(),path.winfo_height()
        cx,cy=w/2,h/2
        survey=d.get("survey")
        if survey:
            measured=survey.get("points",[])
            extent=max([.45]+[max(abs(p[0]),abs(p[1]))*1.25 for p in measured])
            scale=max(1.,min(w,h)/(2.3*extent))
        else:
            scale=max(1.,min(w,h)/4.5)
        project=lambda x,y:(cx+scale*x,cy-scale*y)
        r=ARENA_RADIUS_M*scale
        path.create_oval(cx-r,cy-r,cx+r,cy+r,outline="#53636d",dash=(5,4))
        path.create_line(cx-r,cy,cx+r,cy,fill="#34444f")
        path.create_line(cx,cy-r,cx,cy+r,fill="#34444f")
        path.create_text(10,10,text=(f"SURVEY MAP · +X → · {scale:.0f} px/m" if survey else "WORLD PATH  ·  +X →"),anchor="nw",fill="#cad4db",font=("DejaVu Sans",10))
        points=d.get("path",[])
        if len(points)>1:
            path.create_line(*[v for p in points for v in project(*p)],fill=teal,width=2)
        if survey:
            for sx,sy,value in survey.get("points",[]):
                x,y=project(sx,sy)
                color="#ff9d43" if value>=.60 else "#66ddcb"
                path.create_oval(x-7,y-7,x+7,y+7,fill=color,outline="#1c2933")
        p=d.get("xyz")
        yaw=d.get("yaw_deg")
        if p is not None and yaw is not None:
            x,y=project(*p[:2]);a=math.radians(yaw)
            path.create_oval(x-5,y-5,x+5,y+5,fill=teal,outline=teal)
            path.create_line(x,y,x+23*math.cos(a),y-23*math.sin(a),fill="#5f9ff6",width=3,arrow=tk.LAST)
    def tick():
        rclpy.spin_once(node,timeout_sec=0.)
        d=node.data
        fresh=time.monotonic()-node.receipt<1.0
        status=d.get("state","STARTUP") if fresh else "DISCONNECTED"
        if dynamic and status!=node.last_panel_state:
            print(f"Drive panel state: {status}",flush=True)
            node.last_panel_state=status
        motion_allowed=status in ("READY","STOPPED","RUNNING")
        allowed[0]=motion_allowed
        if not motion_allowed:clear()
        detail=d.get("detail","waiting for telemetry")
        if status=="RUNNING" and d.get("active"):
            active=d["active"].replace("_"," ")
            requested=d.get("requested")
            detail=f"{active.capitalize()} · {d.get('speed','')} speed"
            if requested and requested!=d["active"]:
                detail+=f" · Next: {requested.replace('_',' ')}"
        state.set(f"{status} — {detail}" if fresh else "DISCONNECTED — no motion command")
        if pending[0] is not None and pending[0].done():pending[0]=None
        enable.configure(state="normal" if fresh and status=="SUPPORTED" and pending[0] is None else "disabled")
        slider.configure(state="normal" if status in (("READY","STOPPED","SUPPORTED","RUNNING") if dynamic else ("READY","STOPPED","SUPPORTED")) else "disabled")
        for b in active_buttons:b.configure(state="normal" if motion_allowed else "disabled")
        preset=SPEEDS[speed.get()];speed_label.set(preset.capitalize()+(f" · {(3,4.5,5.5)[speed.get()]:g} cm/s request" if dynamic else ""))
        # Do not infer active movement from stale telemetry. Heartbeat is only
        # sent while held; idle zero also satisfies the neutral interlock.
        wanted=direction() if motion_allowed else None
        node.send(wanted,preset)
        p=d.get("xyz");y=d.get("yaw_deg")
        xyz.set(f"{p[0]:+.2f}, {p[1]:+.2f} m" if p else "—")
        heading.set(f"{y:+.1f}°" if y is not None else "—")
        cycles.set(str(d.get("cycles",0)))
        n=d.get("native")
        m=d.get("metrics") or {}
        metric.set(f"Gait: {d.get('gait','—')} | Last cycle: {m.get('last_cycle_sim_s',0.):.2f} sim s | {m.get('verified_translation_mps',0.):.4f} m/s | sway {1000*m.get('measured_sway_m',0.):.1f} mm\nLast verified world pose: X {n['xyz'][0]:+.3f} m | Y {n['xyz'][1]:+.3f} m | heading {n['yaw_deg']:+.1f}°\nTotal verified translation: {m.get('total_travel_m',0.):.3f} m" if n else "Native Gazebo verification: waiting")
        if dynamic:
            metric.set(f"Measured speed: {m.get('measured_speed_mps',0.)*100:.1f} cm/s  |  Target: {m.get('command_mps',0.)*100:+.1f} cm/s  |  Turn: {math.degrees(m.get('command_turn_rad_s',0.)):+.1f}°/s\nTracking: {m.get('tracking_rad',0.):.3f} rad  |  Ramp: {m.get('ramp',0.)*100:.0f}%  |  Travel: {m.get('total_travel_m',0.):.2f} m" if fresh and n else "Waiting for verified telemetry")
        survey=d.get("survey")
        if survey and not survey_visible[0]:
            title.set("RadScout supervised inspection")
            root.title("RadScout | Inspection")
            survey_frame.pack(fill="x",pady=(8,0),before=body)
            survey_visible[0]=True
        if survey:
            latest=survey.get("latest")
            if latest:
                survey_line.set(f"{'SYNTHETIC SURVEY' if fresh else 'LAST RECORDED SURVEY'} · Index {latest['synthetic_index']:.3f} · {latest['band']} · Peak {survey['peak_index']:.3f} · {survey['samples']} samples")
            survey_log.set("Relative index only (not dose) · CSV: "+survey["csv_path"])
        a=d.get("adaptive")
        if a and not adaptive_visible[0]:
            adaptive_frame.pack(fill="x",pady=(10,0),before=body)
            adaptive_visible[0]=True
        if a:
            live=a.get("live") if fresh else None
            displayed=live or a.get("last_verified_imu")
            if displayed:
                r,p,_=displayed["rpy"]
                attitude.set(f"{'LIVE IMU' if live else 'LAST VERIFIED IMU'}  ·  Roll {math.degrees(r):+.2f}°  ·  Pitch {math.degrees(p):+.2f}°  ·  Height {displayed['xyz'][2]:.3f} m")
            else:
                attitude.set("IMU: waiting for verified measurement")
            cs=a.get("contact_states",{}) if fresh else {}
            required=set(a.get("required_support",[]))
            contacts.set("Support: "+"   ".join(f"{leg.upper()}{'*' if leg in required else ''}: {cs.get(leg,'STALE').replace('NO_CONTACT','OPEN')}" for leg in ("fl","fr","rl","rr"))+"   (* required)")
            trim=a.get("trim_rad",(0.,0.))
            result=a.get("qualification_result")
            suffix=(f" | Recovery {result['reduction_percent']:.1f}%" if result else
                    " | Bias test armed for first forward cycle" if a.get("qualification") else "")
            feedback.set(f"Trim {math.degrees(trim[0]):+.2f}° / {math.degrees(trim[1]):+.2f}° · {a.get('stage') or 'Standing'}"+suffix)
        draw(d)
        root.after(100,tick)
    def close():
        stop();root.destroy()
    root.protocol("WM_DELETE_WINDOW",close)
    root.after(50,tick)
    if dynamic:
        root.after(100,root.focus_set)
        # Clicking a non-focusable label/canvas must still give the operator
        # keyboard focus. The actual GUI smoke uses this same path.
        root.bind("<Button-1>",lambda e:root.focus_force(),add="+")
    try:root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():node.send()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=="__main__":
    main()
