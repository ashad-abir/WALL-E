#!/usr/bin/env python3
"""Live RPLIDAR scan + SLAM map in a browser: http://<pi-ip>:8080 (read-only)."""
import json, math, threading
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid

state = {"scan": [], "map": None}
lock = threading.Lock()

PAGE = b"""<!doctype html><html><head><meta charset=utf-8><title>WALL-E lidar</title>
<style>body{margin:0;background:#111;color:#ddd;font:14px sans-serif}#c{display:block;margin:auto}
#i{position:fixed;top:8px;left:12px}</style></head><body><div id=i>connecting...</div><canvas id=c></canvas>
<script>
const c=document.getElementById('c'),x=c.getContext('2d'),info=document.getElementById('i');
let mapImg=null,mapInfo=null,mapStamp=-1,R=6;
function size(){c.width=innerWidth;c.height=innerHeight}size();onresize=size;
async function loadMap(){const m=await (await fetch('/map')).json();if(!m)return;mapInfo=m;
 const im=x.createImageData(m.w,m.h);for(let i=0;i<m.d.length;i++){const v=m.d[i],
 g=v<0?40:(v>50?230:90);const row=m.h-1-Math.floor(i/m.w),col=i%m.w,j=(row*m.w+col)*4;
 im.data[j]=v>50?240:g;im.data[j+1]=v>50?240:g;im.data[j+2]=v>50?240:(v<0?40:110);im.data[j+3]=255}
 mapImg=await createImageBitmap(im)}
async function tick(){try{const s=await (await fetch('/scan')).json();
 if(s.map_stamp!==mapStamp){mapStamp=s.map_stamp;await loadMap()}
 const k=Math.min(c.width,c.height)/(2*R),cx=c.width/2,cy=c.height/2;x.fillStyle='#111';x.fillRect(0,0,c.width,c.height);
 if(mapImg&&mapInfo){x.imageSmoothingEnabled=false;x.drawImage(mapImg,cx+(mapInfo.ox-s.px)*k,cy-(mapInfo.oy+mapInfo.h*mapInfo.res-s.py)*k,mapInfo.w*mapInfo.res*k,mapInfo.h*mapInfo.res*k)}
 x.strokeStyle='#333';for(let r=1;r<=R;r++){x.beginPath();x.arc(cx,cy,r*k,0,7);x.stroke()}
 x.fillStyle='#ff3b3b';for(const [a,d] of s.pts){const t=a+s.pyaw;x.fillRect(cx+Math.cos(t)*d*k-2,cy-Math.sin(t)*d*k-2,4,4)}
 x.fillStyle='#3bf';x.beginPath();x.arc(cx,cy,6,0,7);x.fill();
 info.textContent=`live: ${s.pts.length} points, ${s.hz.toFixed(1)} scans/s | rings = 1 m | red = lidar, white = mapped walls`}
 catch(e){info.textContent='waiting for Pi...'}setTimeout(tick,150)}tick();
</script></body></html>"""


class Viewer(Node):
    def __init__(self):
        super().__init__("live_view")
        self.times, self.pose = [], (0.0, 0.0, 0.0)
        self.create_subscription(LaserScan, "/scan_filtered", self.on_scan, qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
        from tf2_ros import Buffer, TransformListener
        self.tf = Buffer(); TransformListener(self.tf, self)
        self.create_timer(0.1, self.update_pose)

    def update_pose(self):
        try:
            t = self.tf.lookup_transform("map", "laser", rclpy.time.Time()).transform
        except Exception:
            return
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (t.translation.x, t.translation.y, yaw)

    def on_scan(self, m):
        now = self.get_clock().now().nanoseconds / 1e9
        self.times = [t for t in self.times if now - t < 2] + [now]
        pts = [(m.angle_min + i * m.angle_increment, r) for i, r in enumerate(m.ranges)
               if math.isfinite(r) and m.range_min < r < m.range_max]
        with lock:
            state["scan"] = pts
            state["hz"] = len(self.times) / 2.0

    def on_map(self, m):
        i = m.info
        with lock:
            state["map"] = {"w": i.width, "h": i.height, "res": i.resolution,
                            "ox": i.origin.position.x, "oy": i.origin.position.y, "d": list(m.data)}
            state["map_stamp"] = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def send(self, body, kind):
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/":
            return self.send(PAGE, "text/html")
        with lock:
            if self.path == "/scan":
                px, py, yaw = node.pose
                body = {"pts": [[round(a, 4), round(r, 3)] for a, r in state["scan"]],
                        "hz": state.get("hz", 0.0), "px": px, "py": py, "pyaw": yaw,
                        "map_stamp": state.get("map_stamp", -1)}
            elif self.path == "/map":
                body = state["map"]
            else:
                self.send_error(404); return
        self.send(json.dumps(body).encode(), "application/json")


rclpy.init()
node = Viewer()
threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
ThreadingHTTPServer(("0.0.0.0", 8080), Handler).serve_forever()
