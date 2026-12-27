#!/usr/bin/env python3
"""Read-only observed occupancy and verified endpoint display; never commands motion."""
import json
import time
import tkinter as tk
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from navigation_core import SAFE_GOAL, BLOCKED_GOAL

class Display(Node):
    def __init__(self):
        super().__init__("radscout_navigation_display")
        self.data={};self.received=0.
        self.sub=self.create_subscription(String,"/radscout/teleop/telemetry",self.update,1)
    def update(self,msg):
        try:self.data=json.loads(msg.data);self.received=time.monotonic()
        except ValueError:pass

def main():
    rclpy.init();node=Display()
    root=tk.Tk();root.title("RadScout | Navigation & inspection")
    root.geometry("660x750");root.configure(bg="#101820")
    def label(text,size=12,color="#dce4e8"):
        w=tk.Label(root,text=text,bg="#101820",fg=color,font=("DejaVu Sans",size),anchor="w",justify="left",wraplength=620)
        w.pack(fill="x",padx=18,pady=4)
        return w
    label("RadScout navigation",21,"#f3f7f8")
    status=label("Waiting for verified standing pose")
    metrics=label("Scan: —     Survey: —",14,"#66ddcb")
    canvas=tk.Canvas(root,bg="#26343e",height=500,highlightthickness=0)
    canvas.pack(fill="both",expand=True,padx=18,pady=10)
    label("Free    •    Unknown    •    Obstacle    •    Verified robot pose")
    label("Ideal CPU range model · static scene · endpoint updates only",10)
    last=[None];closed=[False]
    def tick():
        if closed[0]:return
        rclpy.spin_once(node,timeout_sec=0.)
        data=node.data;nav=data.get("navigation")
        status.configure(text=f"{data.get('state','STARTUP')} — {data.get('detail','Waiting for telemetry')}"+
                         ("  (last received)" if time.monotonic()-node.received>2. else ""))
        if nav:
            survey=data.get("survey") or {}
            metrics.configure(text=f"Cycle {nav['cycle']}   |   X {nav['xyz'][0]:+.3f} m   |   Survey samples {survey.get('samples',0)}")
            key=(nav["cycle"],canvas.winfo_width(),canvas.winfo_height())
            if key!=last[0]:
                last[0]=key;canvas.delete("all")
                width,height=max(1,canvas.winfo_width()),max(1,canvas.winfo_height())
                # Focus on the 2.5 m square around the inspection corridor.
                span=2.5;scale=min(width,height)/span
                ox=width/2;oy=height/2
                def point(x,y):return ox+scale*x,oy-scale*y
                n=nav["size"];res=nav["resolution"];origin=nav["origin"]
                colors={-1:"#43525b",0:"#cad7d8",100:"#b55f2d"}
                for j in range(n):
                    y=origin+j*res
                    if not -span/2-res<y<span/2:continue
                    for i in range(n):
                        x=origin+i*res
                        if not -span/2-res<x<span/2:continue
                        a,b=point(x,y);c,d=point(x+res,y+res)
                        canvas.create_rectangle(a,d,c,b,fill=colors[nav["grid"][j*n+i]],outline="")
                for goal,color,name in ((SAFE_GOAL,"#087c75","INSPECT"),(BLOCKED_GOAL,"#9f3325","BLOCKED")):
                    x,y=point(*goal);canvas.create_oval(x-6,y-6,x+6,y+6,outline=color,width=3)
                    canvas.create_text(x,y-15,text=name,fill=color,font=("DejaVu Sans",9,"bold"))
                x,y=point(*nav["xyz"][:2])
                canvas.create_oval(x-7,y-7,x+7,y+7,fill="#136eef",outline="#ffffff",width=2)
                canvas.create_text(10,10,anchor="nw",text="+X →   +Y ↑",fill="#ffffff")
        root.after(100,tick)
    def close():
        closed[0]=True;root.destroy()
    root.protocol("WM_DELETE_WINDOW",close)
    root.after(100,tick)
    try:root.mainloop()
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=="__main__":main()
