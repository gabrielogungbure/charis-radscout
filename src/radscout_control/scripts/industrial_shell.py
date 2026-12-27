"""Original industrial quadruped visual package; never modify physics elements.

This is a cosmetic concept, not a model of any commercial quadruped, its
sensors, actuator geometry or mass/inertia. The baseline remains default.
"""
import math
import xml.etree.ElementTree as ET

AMBER="0.94 0.66 0.16 1"
DARK="0.075 0.11 0.14 1"
METAL="0.34 0.41 0.44 1"
GLASS="0.10 0.34 0.41 1"
LIGHT="0.27 0.85 0.75 1"

def colour(v,rgba):
    m=v.find("material")
    if m is not None:v.remove(m)
    m=ET.SubElement(v,"material")
    ET.SubElement(m,"ambient").text=rgba
    ET.SubElement(m,"diffuse").text=rgba

def element(link,name,xyz,rgba,kind="box",size=(),rpy=(0,0,0)):
    v=ET.SubElement(link,"visual",name="industrial_"+name)
    ET.SubElement(v,"pose").text=" ".join(map(str,(*xyz,*rpy)))
    geom=ET.SubElement(ET.SubElement(v,"geometry"),kind)
    if kind=="box":ET.SubElement(geom,"size").text=" ".join(map(str,size))
    elif kind=="cylinder":
        ET.SubElement(geom,"radius").text=str(size[0]);ET.SubElement(geom,"length").text=str(size[1])
    else:raise ValueError("Unsupported visual primitive")
    colour(v,rgba)
    return v

def decorate(model,chassis):
    body=model.find(f"link[@name='{chassis}']")
    if body is None:raise ValueError("Industrial shell requires original chassis")
    for v in list(body.findall("visual")):
        if v.get("name") in ("front_blue_face","centre_roof_line"):body.remove(v)
        else:colour(v,DARK)
    # Separate aluminium/composite upper fairing, impact bumpers, flat rail.
    element(body,"roof",(0,0,.053),AMBER,size=(.448,.218,.018))
    element(body,"roof_spine",(-.034,0,.064),DARK,size=(.285,.055,.012))
    element(body,"payload_rail",(-.034,0,.073),METAL,size=(.240,.025,.008))
    for side in (-1,1):
        element(body,f"side_skin_{side}",(0,side*.118,.012),AMBER,size=(.337,.010,.074))
        element(body,f"side_inset_{side}",(-.031,side*.125,.011),DARK,size=(.145,.004,.033))
        for j in range(4):
            element(body,f"vent_{side}_{j}",(-.080+j*.032,side*.128,.011),METAL,size=(.008,.004,.025))
    for sign in (-1,1):
        element(body,f"bumper_{sign}",(sign*.235,0,-.030),DARK,size=(.020,.236,.040))
    # Front sensor bar and two illustrative optical ports, not simulated sensors.
    element(body,"sensor_bar",(.235,0,.015),METAL,size=(.018,.170,.061))
    for side in (-1,1):
        element(body,f"optical_shroud_{side}",(.249,side*.045,.015),DARK,"cylinder",(.024,.012),(0,math.pi/2,0))
        element(body,f"optical_window_{side}",(.256,side*.045,.015),GLASS,"cylinder",(.017,.004),(0,math.pi/2,0))
    element(body,"status_strip",(.247,0,.047),LIGHT,size=(.005,.076,.006))
    # Original compact leg styling. Overlay visuals only; existing collision
    # and inertial geometry remain exactly identical.
    for link in model.findall("link"):
        name=link.get("name","")
        if not name.startswith(("fl_","fr_","rl_","rr_")):continue
        side=1 if name.startswith(("fl_","rl_")) else -1
        if name.endswith("hip_link"):
            for v in link.findall("visual"):colour(v,DARK)
            element(link,"hip_endcap",(0,side*.066,0),AMBER,"cylinder",(.030,.010),(math.pi/2,0,0))
        elif name.endswith("thigh_link"):
            for v in link.findall("visual"):colour(v,METAL)
            element(link,"leg_cover",(0,0,-.100),AMBER,size=(.053,.047,.142))
            element(link,"knee_endcap",(0,side*.024,-.180),DARK,"cylinder",(.025,.012),(math.pi/2,0,0))
        elif name.endswith("shank_link"):
            for v in link.findall("visual"):
                if v.find("geometry/sphere") is None:colour(v,DARK)
            element(link,"shin_guard",(.015,0,-.096),METAL,size=(.018,.034,.134))
