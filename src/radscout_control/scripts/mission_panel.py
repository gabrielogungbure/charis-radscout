#!/usr/bin/env python3
"""Supervised mission console; no direct velocity or joint command publisher."""
import argparse
import json
import sys
import time
import tkinter as tk
import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger
from navigation_core import SAFE_GOAL, BLOCKED_GOAL
from mission_supervisor import PREFIX

ACTIONS=("start","start_blocked","pause","resume","abort","return_home")
class Panel(Node):
    def __init__(self,observe_only,dynamic=False):
        super().__init__("radscout_mission_panel")
        self.observe=observe_only;self.status={};self.drive={};self.receipt=0.
        self.sub=self.create_subscription(String,PREFIX+"/status",self.on_status,1)
        self.dsub=self.create_subscription(String,"/radscout/dynamic/telemetry" if dynamic else "/radscout/teleop/telemetry",self.on_drive,1)
        self.heartbeat=None if observe_only else self.create_publisher(Empty,PREFIX+"/heartbeat",1)
        self.mission_clients={} if observe_only else {a:self.create_client(Trigger,PREFIX+"/"+a) for a in ACTIONS}
        self.future=None;self.result=""
    def on_status(self,msg):
        try:self.status=json.loads(msg.data);self.receipt=time.monotonic()
        except ValueError:pass
    def on_drive(self,msg):
        try:self.drive=json.loads(msg.data)
        except ValueError:pass
    def request(self,action):
        if self.observe or (self.future is not None and not self.future.done()):return
        client=self.mission_clients[action]
        if not client.service_is_ready():self.result="Mission service not ready";return
        self.future=client.call_async(Trigger.Request());self.result="Request sent"
    def poll(self):
        if self.heartbeat:self.heartbeat.publish(Empty())
        if self.future is not None and self.future.done():
            try:
                r=self.future.result();self.result=r.message if r.success else "Refused: "+r.message
            except Exception as e:self.result=str(e)
            self.future=None

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("--observe-only",choices=("true","false"),default="false")
    p.add_argument("--mobility",default="continuous")
    args=p.parse_args(remove_ros_args(sys.argv)[1:]);route=args.mobility=="survey";dynamic=args.mobility in ("dynamic","survey")
    rclpy.init();node=Panel(args.observe_only=="true",dynamic)
    root=tk.Tk();root.title("RadScout | Mission control");root.geometry("690x795");root.minsize(590,650)
    bg="#101820";teal="#66ddcb";fg="#e4edf0";root.configure(bg=bg)
    def label(text,size=12,color=fg):
        w=tk.Label(root,text=text,bg=bg,fg=color,font=("DejaVu Sans",size),anchor="w",justify="left",wraplength=625)
        w.pack(fill="x",padx=18,pady=3);return w
    label("RadScout industrial survey" if route else "RadScout dynamic mission" if dynamic else "RadScout mission control",21,"#f3f7f8")
    state=label("WAITING — simulator startup",14,teal)
    metrics=label("World position  —    |    Cycles  —    |    Survey  —",12)
    dwell=label("Inspection dwell  —",12)
    if route:survey_line=label("Waypoint survey —",11)
    controls=tk.Frame(root,bg=bg);controls.pack(fill="x",padx=18,pady=8)
    buttons={}
    for i,(action,title) in enumerate(zip(ACTIONS,("Start survey" if route else "Start inspection","Test blocked goal","Pause","Resume","Abort / stop","Return home"))):
        b=tk.Button(controls,text=title,command=lambda a=action:node.request(a),font=("DejaVu Sans",10,"bold"),
                    relief="flat",padx=10,pady=8,bg="#dce6e6" if action!="abort" else "#e6b89e",fg="#10242c")
        b.grid(row=i//3,column=i%3,sticky="ew",padx=3,pady=3);controls.grid_columnconfigure(i%3,weight=1);buttons[action]=b
    response=label("Automated qualification · read-only" if node.observe else "Waiting for mission supervision",10)
    canvas=tk.Canvas(root,bg="#26343e",highlightthickness=0)
    canvas.pack(fill="both",expand=True,padx=18,pady=8)
    label("White: free   •   Grey: unknown   •   Orange: obstacle   •   Blue: robot",10)
    if route:label("Teal: survey waypoint   •   Magenta: high synthetic index (not radiation dose)",10)
    label("Static simulation • verified endpoint map • controlled deceleration" if dynamic else "Static simulation • verified endpoint map • stop at cycle boundary",10)
    last=[None];closed=[False];visible=[False]
    def tick():
        if closed[0]:return
        for _ in range(3):rclpy.spin_once(node,timeout_sec=0.)
        node.poll();s=node.status;data=node.drive;n=data.get("navigation")
        if not visible[0] and root.winfo_viewable():
            visible[0]=True
            print("MISSION PANEL VISIBLE: "+("read-only" if node.observe else "interactive"),flush=True)
        live=time.monotonic()-node.receipt<2 and s.get("telemetry_live")
        mode=s.get("state","WAITING")
        state.configure(text=f"{mode} — {s.get('detail','Waiting for mission supervisor')}" if live else "WAITING / STALE — awaiting live telemetry")
        if n:
            xyz=data.get("xyz",n["xyz"]) if dynamic else n["xyz"]
            if dynamic:
                velocity=(data.get("metrics") or {}).get("measured_speed_mps",0.)
                metrics.configure(text=f"X {xyz[0]:+.3f} m    Y {xyz[1]:+.3f} m    |    {velocity*100:.1f} cm/s   |   Segments {s.get('cycles',0)}   |   Survey {(data.get('survey') or {}).get('samples',0)}")
            else:metrics.configure(text=f"X {xyz[0]:+.3f} m   Y {xyz[1]:+.3f} m   |   Cycles {s.get('cycles',0)}   |   Survey {(data.get('survey') or {}).get('samples',0)}")
        dwell.configure(text=f"Inspection dwell {s.get('dwell_sim_s',0):.1f} / {s.get('dwell_required_s',5):.1f} simulated s")
        if route:
            checkpoints=s.get("checkpoints") or []
            peak=(data.get("survey") or {}).get("peak_index")
            high=sum(p["band"]=="HIGH" for p in checkpoints)
            survey_line.configure(text=f"Waypoints {len(checkpoints)}/2  |  High-index stops {high}  |  Peak index {peak:.3f}" if peak is not None else "Waypoints 0/2  |  Awaiting verified samples")
        if not node.observe:response.configure(text=node.result or ("Supervision active" if s.get("supervision_live") else "Awaiting supervision"))
        available={"start":mode in ("IDLE","COMPLETE","BLOCKED","ABORTED"),
                   "start_blocked":mode in ("IDLE","COMPLETE","BLOCKED","ABORTED"),
                   "pause":mode in ("OUTBOUND","DWELL","RETURN"),"resume":mode=="PAUSED",
                   "abort":mode in ("ARMING","OUTBOUND","DWELL","RETURN","PAUSED","PAUSING"),
                   "return_home":mode in ("ABORTED","BLOCKED","PAUSED")}
        for action,b in buttons.items():
            # Abort remains available on briefly lost telemetry; heartbeat
            # timeout independently requests stop if the GUI disappears.
            ready=(live or action=="abort") and available[action] and not node.observe and node.future is None
            b.configure(state="normal" if ready else "disabled")
        if n:
            key=(n["cycle"],canvas.winfo_width(),canvas.winfo_height(),s.get("mission_id"),mode)
            if key!=last[0]:
                last[0]=key;canvas.delete("all")
                w,h=max(1,canvas.winfo_width()),max(1,canvas.winfo_height())
                span=2.5;scale=min(w,h)/span;ox=w/2;oy=h/2
                def point(x,y):return ox+scale*x,oy-scale*y
                size=n["size"];res=n["resolution"];origin=n["origin"]
                colors={-1:"#43525b",0:"#cad7d8",100:"#b55f2d"}
                for j in range(size):
                    y=origin+j*res
                    if not -span/2-res<y<span/2:continue
                    for i in range(size):
                        x=origin+i*res
                        if not -span/2-res<x<span/2:continue
                        a,b=point(x,y);c,d=point(x+res,y+res)
                        canvas.create_rectangle(a,d,c,b,fill=colors[n["grid"][j*size+i]],outline="")
                goals=[(s.get("home") or (0.,0.),"#124a58","HOME",16),(BLOCKED_GOAL,"#9f3325","BLOCKED",-15)]
                if route:
                    from route_core import ROUTE_POINTS
                    goals.extend((p,"#087c75",f"WP{i+1}",-18-19*i) for i,p in enumerate(ROUTE_POINTS))
                else:goals.append((SAFE_GOAL,"#087c75","INSPECT",-15))
                for goal,color,name,offset in goals:
                    x,y=point(*goal);canvas.create_oval(x-5,y-5,x+5,y+5,outline=color,width=2)
                    canvas.create_text(x,y+offset,text=name,fill=color,font=("DejaVu Sans",9,"bold"))
                if route:
                    for pt in (data.get("survey") or {}).get("points",[]):
                        x,y=point(*pt[:2]);c="#b12880" if pt[2]>=.60 else "#389bab"
                        canvas.create_rectangle(x-3,y-3,x+3,y+3,fill=c,outline="white")
                if data.get("path") and not dynamic:
                    coords=[v for p in data["path"] for v in point(*p)]
                    if len(coords)>=4:canvas.create_line(*coords,fill="#137b92",width=1)
                if not dynamic:
                    x,y=point(*n["xyz"][:2]);canvas.create_oval(x-7,y-7,x+7,y+7,fill="#136eef",outline="#fff",width=2)
                canvas.create_text(10,10,anchor="nw",text="+X →   +Y ↑",fill="#ffffff")
            if dynamic:
                canvas.delete("moving")
                w,h=max(1,canvas.winfo_width()),max(1,canvas.winfo_height())
                scale=min(w,h)/2.5
                def live_point(x,y):return w/2+scale*x,h/2-scale*y
                coords=[v for p in data.get("path",[]) for v in live_point(*p)]
                if len(coords)>=4:canvas.create_line(*coords,fill="#137b92",width=1,tags="moving")
                x,y=live_point(*(data.get("xyz") or n["xyz"])[:2])
                canvas.create_oval(x-7,y-7,x+7,y+7,fill="#136eef",outline="#fff",width=2,tags="moving")
        root.after(100,tick)
    def close():closed[0]=True;root.destroy()
    root.protocol("WM_DELETE_WINDOW",close);root.after(100,tick)
    try:root.mainloop()
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=="__main__":main()
