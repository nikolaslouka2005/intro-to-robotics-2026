"""Draws the report figures.

Usage: make_figures.py <lab4 dir> <results dir> <output dir>
The results dir must hold vel.npz and force.npz from run_controllers.py.
"""
import os, sys
import numpy as np, matplotlib; matplotlib.use("Agg")
LAB, RES, OUT = sys.argv[1:4]
os.makedirs(OUT, exist_ok=True)
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Wedge
plt.rcParams.update({"font.family":["Arial","DejaVu Sans"],"font.size":8,"axes.edgecolor":"#c9c9c9","axes.linewidth":.8,"xtick.color":"#666","ytick.color":"#666","axes.labelcolor":"#444","text.color":"#191919"})
INK,MUT="#191919","#555555"
KIND={"node":("#e6f0fc","#257de0"),"tool":("#e4f6f1","#00997b"),"hw":("#f1f1f1","#9a9a9a")}
def canvas(w,h):
    f=plt.figure(figsize=(w,h)); a=f.add_axes([0,0,1,1]); a.set_xlim(0,w); a.set_ylim(0,h); a.axis("off"); return f,a
def box(a,x,y,w,h,t,k="node",sub=None):
    fc,ec=KIND[k]; a.add_patch(FancyBboxPatch((x-w/2,y-h/2),w,h,boxstyle="round,pad=0,rounding_size=.06",fc=fc,ec=ec,lw=1))
    a.text(x,y+(.085 if sub else 0),t,ha="center",va="center",fontsize=8,color=INK,fontweight="bold" if k!="hw" else "normal",linespacing=1.1)
    if sub: a.text(x,y-.095,sub,ha="center",va="center",fontsize=7,color=MUT)
def arr(a,p,q,t=None,sub=None,dy=.05,both=False,at=None,ha="center",cs=None):
    a.annotate("",xy=q,xytext=p,arrowprops=dict(arrowstyle="<|-|>" if both else "-|>",color="#555",lw=1.1,shrinkA=0,shrinkB=0,mutation_scale=9,connectionstyle=cs or "arc3"))
    if t:
        x,y=at or ((p[0]+q[0])/2,(p[1]+q[1])/2)
        a.text(x,y+dy,t,ha=ha,va="bottom",fontsize=7.4,color=INK)
        if sub: a.text(x,y-dy,sub,ha=ha,va="top",fontsize=6.8,color=MUT,style="italic")
def head(a,x,y,t): a.text(x,y,t,fontsize=8.5,fontweight="bold",color=INK,va="center")
W=6.5
# 1 --- Lab 1
f,a=canvas(W,2.55)
head(a,.05,2.42,"(α) Luna"); y=1.95
box(a,1.1,y,1.45,.46,"luna_commander","node","χρονιστής: period"); box(a,3.75,y,1.45,.46,"luna_driver","node","ολοκλήρωση θέσης"); box(a,5.85,y,1.1,.46,"Τερματικό","hw","ros2 topic echo")
arr(a,(1.83,y),(3.02,y),"/cmd_vel","Twist"); arr(a,(4.48,y),(5.3,y),"/pose","Pose2D")
head(a,.05,1.42,"(β) LED και κουμπί"); 
box(a,2.0,1.02,1.5,.42,"blink_led_publisher","node","ανά blink_led_period"); box(a,2.0,.32,1.5,.42,"button_publisher","node","ανά 10 ms")
box(a,.5,.32,.8,.42,"Κουμπί","hw","GPIO 3"); arr(a,(.9,.32),(1.25,.32))
box(a,4.55,.67,1.25,.42,"led_subscriber","node","callback"); box(a,6.0,.67,.8,.42,"LED","hw","GPIO 4"); arr(a,(5.18,.67),(5.6,.67))
arr(a,(2.75,1.02),(3.92,.74)); arr(a,(2.75,.32),(3.92,.60)); a.text(3.1,.67,"/led_topic",ha="center",va="bottom",fontsize=7.4); a.text(3.1,.64,"LedValue",ha="center",va="top",fontsize=6.8,color=MUT,style="italic")
f.savefig(f"{OUT}/lab1_nodes.png",dpi=300)
# 2 --- Lab 2
f,a=canvas(W,2.72)
for y,t,src,ssub,tp,ty,nd,nsub,hw,hs in [(2.06,"(α) Διπλό εκκρεμές","Τερματικό","ros2 topic pub","/equilibrium","Int32","double_pendulum\n_node",None,"Κινητήρες MD80","CAN, PD εμπέδησης"),(.74,"(β) myArm 300 Pi","joint_state_\npublisher_gui",None,"/joint_states\n_targets","JointState","simple_control\n_node",None,"myArm","σειριακή θύρα")]:
    head(a,.05,y+.5,t)
    box(a,.6,y,1.05,.46,src,"hw" if ssub else "tool",ssub); box(a,2.55,y,1.15,.46,nd); box(a,4.45,y,1.05,.46,"robot_state_\npublisher","tool"); box(a,6.0,y,.8,.46,"RViz2","tool")
    arr(a,(1.13,y),(1.97,y),tp,ty); arr(a,(3.13,y),(3.92,y),"/joint_states","JointState"); arr(a,(4.98,y),(5.6,y),"/tf")
    box(a,2.55,y-.58,1.5,.25,hw+" ("+("CAN" if "MD80" in hw else "σειριακή")+")","hw"); arr(a,(2.55,y-.23),(2.55,y-.455),both=True)
    a.text(4.45,y-.32,"+ URDF (robot_description)",ha="center",va="center",fontsize=7,color=MUT)
f.savefig(f"{OUT}/lab2_dataflow.png",dpi=300)
# 3 --- Lab 3
f,a=canvas(W,2.6)
for y,t,hw,drv,tp,ty,nd,o,os_ in [(1.88,"(α) Κάμερα","Κάμερα\nC270","v4l2_camera","/image_raw","Image","aruco_detector","/tf, /marker","Transform,\nMarker"),(.6,"(β) LiDAR","RPLIDAR\nA1M8","rplidar_node","/scan","LaserScan","radar","/radar_marker","Marker")]:
    head(a,.05,y+.6,t)
    box(a,.38,y,.62,.42,hw,"hw"); box(a,1.38,y,.86,.42,drv,"tool"); box(a,2.95,y,1.0,.42,nd); box(a,4.55,y,.6,.42,"RViz2","tool")
    arr(a,(.69,y),(.95,y)); arr(a,(1.81,y),(2.45,y),tp,ty); arr(a,(3.45,y),(4.25,y),o,os_)
    a.plot([1.38,1.38,4.55],[y-.21,y-.42,y-.42],color="#555",lw=1.1); arr(a,(4.55,y-.42),(4.55,y-.21))
# sector sketch
cx,cy,r=5.05,.95,1.0
a.add_patch(Wedge((cx,cy),r,-32,32,fc="#e6f0fc",ec="#257de0",lw=1)); a.plot([cx],[cy],"o",ms=7,color="#555")
th=np.radians(14); ox,oy=cx+.72*np.cos(th),cy+.72*np.sin(th); a.plot([cx,ox],[cy,oy],color="#555",lw=1,ls=(0,(4,3))); a.plot([ox],[oy],"o",ms=9,color="#ec4647")
a.plot([6.1],[1.95],"o",ms=6,color="#b5b5b5"); 
a.text(5.44,.90,"r",fontsize=8.5,style="italic",ha="center"); a.text(5.07,.74,"LiDAR",fontsize=7,ha="center",color=MUT)
a.text(5.75,.27,"min / max_radar_angle",fontsize=7,ha="center",color=MUT); a.text(5.6,1.62,"trigger_distance",fontsize=7,ha="center",color=MUT); a.annotate("",xy=(cx+r*np.cos(np.radians(26)),cy+r*np.sin(np.radians(26))),xytext=(5.72,1.6),arrowprops=dict(arrowstyle="-",color="#999",lw=.7))
head(a,4.98,2.48,"(γ) Τομέας ανίχνευσης"); a.text(6.1,2.05,"αγνοείται",fontsize=6.8,ha="center",color=MUT)
f.savefig(f"{OUT}/lab3_sensors.png",dpi=300)
# 5 --- Lab 5
f,a=canvas(W,2.35); y=1.75
box(a,.42,y,.7,.44,"RPLIDAR\nA1M8","hw"); box(a,1.42,y,.9,.44,"rplidar_node","tool"); box(a,2.92,y,.9,.44,"radar_node","node","πλησιέστερο"); box(a,4.75,y,1.05,.44,"myarm_node","node","TF → IK"); box(a,6.08,y,.7,.44,"myArm","hw","send_angles")
arr(a,(.77,y),(.97,y)); arr(a,(1.87,y),(2.47,y),"/scan"); arr(a,(3.37,y),(4.22,y),"/obstacle_pose","PoseStamped"); arr(a,(5.28,y),(5.73,y),both=True)
yb=.45; box(a,2.0,yb,1.0,.44,"RViz2","tool"); box(a,4.75,yb,1.05,.44,"robot_state_\npublisher","tool")
arr(a,(4.75,y-.22),(4.75,yb+.22),"/joint_states",at=(4.8,1.06),dy=0,ha="left"); arr(a,(4.22,yb),(2.5,yb),"/tf")
a.plot([2.92,2.92],[y-.22,1.1],color="#555",lw=1.1); a.plot([2.92,2.0],[1.1,1.1],color="#555",lw=1.1); arr(a,(2.0,1.1),(2.0,yb+.22)); a.text(2.46,1.13,"/radar_marker",fontsize=7.4,ha="center",va="bottom")
box(a,4.75,2.2,1.75,.2,"static_transform_publisher","tool"); arr(a,(4.75,2.1),(4.75,y+.22)); a.text(4.8,2.035,"/tf_static",fontsize=7.2,va="center")
f.savefig(f"{OUT}/lab5_pipeline.png",dpi=300)
def render_kuka(d):
    """Still image of the arm on the circle, posed from the saved torque-control run."""
    import mujoco as mj
    m=mj.MjModel.from_xml_path(LAB+"/scene_motor.xml"); m.vis.global_.offwidth=1400; m.vis.global_.offheight=1100
    D=mj.MjData(m); i=np.searchsorted(d["t"],22.0); D.qpos[:]=d["q"][i]; mj.mj_forward(m,D)
    r=mj.Renderer(m,1100,1400); c=mj.MjvCamera(); c.lookat[:]=[0,0,.52]; c.distance=1.75; c.azimuth=140; c.elevation=-20
    r.update_scene(D,c); sc=r.scene
    a=np.linspace(0,2*np.pi,121)
    for k in range(120):
        if sc.ngeom>=sc.maxgeom: break
        g=sc.geoms[sc.ngeom]; mj.mjv_initGeom(g,mj.mjtGeom.mjGEOM_CAPSULE,np.zeros(3),np.zeros(3),np.zeros(9),np.array([.16,.47,.84,1],dtype=np.float32))
        p=lambda x:np.array([.4*np.cos(x),.4*np.sin(x),.8]); mj.mjv_connector(g,mj.mjtGeom.mjGEOM_CAPSULE,.006,p(a[k]),p(a[k+1])); sc.ngeom+=1
    return r.render()
# 4 --- results
B,O="#257de0","#f47230"; v,F=np.load(f"{RES}/vel.npz"),np.load(f"{RES}/force.npz")
f=plt.figure(figsize=(W,4.15)); g=f.add_gridspec(2,2,left=.085,right=.985,top=.885,bottom=.095,hspace=.42,wspace=.2)
ax=f.add_axes([.01,.545,.47,.345]); im=render_kuka(F); h,w=im.shape[:2]; ax.imshow(im[int(.05*h):int(.97*h)]); ax.axis("off"); ax.set_title("(α) KUKA iiwa 14, επιθυμητός κύκλος",fontsize=8.5,loc="left",fontweight="bold")
def style(ax,t,yl): ax.set_title(t,fontsize=8.5,loc="left",fontweight="bold"); ax.set_ylabel(yl); ax.set_xlabel("Χρόνος (s)",labelpad=1); ax.set_xlim(0,84); ax.grid(color="#e8e8e8",lw=.7); ax.set_axisbelow(True); [ax.spines[s].set_visible(False) for s in("top","right")]; ax.tick_params(length=2)
def tr(d): m=(d["t"]>0)&(d["t"]<=84); return m,d["t"][m]
mv,tv=tr(v); mf,tf=tr(F); er=lambda d,m:np.linalg.norm(d["pd"]-d["p"],axis=1)[m]*1000
ax=f.add_subplot(g[0,1]); style(ax,"(β) Σφάλμα θέσης","mm (λογ. κλίμακα)"); l1,=ax.semilogy(tv,er(v,mv),color=B,lw=1.7); l2,=ax.semilogy(tf,er(F,mf),color=O,lw=1.7); ax.set_ylim(5e-3,2e3); ax.set_yticks([.01,.1,1,10,100,1000],["0,01","0,1","1","10","100","1000"]); ax.minorticks_off()
ax=f.add_subplot(g[1,0]); style(ax,"(γ) Σφάλμα προσανατολισμού","μοίρες"); ax.plot(tv,v["ang"][mv],color=B,lw=1.7); ax.plot(tf,F["ang"][mf],color=O,lw=1.7); ax.set_ylim(-3,95)
ax=f.add_subplot(g[1,1]); style(ax,"(δ) Γωνία άρθρωσης 1","μοίρες"); ax.plot(tv,np.degrees(v["q"][mv,0]),color=B,lw=1.7); ax.plot(tf,np.degrees(F["q"][mf,0]),color=O,lw=1.7); ax.axhline(170,color=MUT,lw=1.1,ls=(0,(6,4)),zorder=1); ax.text(1.5,186,"όριο 170°",fontsize=7,color=MUT,va="bottom"); ax.set_ylim(-190,700); ax.set_yticks([-180,0,180,360,540])
f.legend([l1,l2],["Έλεγχος ταχύτητας (κινηματικός)","Έλεγχος ροπής (δυναμικός)"],loc="upper center",ncol=2,frameon=False,fontsize=8,bbox_to_anchor=(.53,1.0),handlelength=1.6)
f.savefig(f"{OUT}/lab4_results.png",dpi=300)
