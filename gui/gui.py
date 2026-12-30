import json, socket, time, csv, tkinter as tk
from tkinter import ttk
from collections import deque
import matplotlib
matplotlib.use('TkAgg')
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
root=tk.Tk(); root.title('Sensor Telemetry | ESP32-S3'); root.geometry('1100x760')
sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); sock.bind(('',5008)); sock.setblocking(False)
status=tk.StringVar(value='Waiting for UDP :5008'); ttk.Label(root,textvariable=status,font=('Arial',15)).pack(pady=8)
info=tk.StringVar(); ttk.Label(root,textvariable=info,justify='left').pack(pady=6)
fig=Figure(figsize=(10,6),layout='tight'); axes=list(fig.subplots(2,2).flat)
keys=[('ax','ay','az'),('gx','gy','gz'),('roll','pitch'),('tof_mm',)]
labels=['Acceleration (g)','Gyroscope (deg/s)','Gravity tilt (deg)','ToF (mm)']; history=deque(maxlen=200)
canvas=FigureCanvasTkAgg(fig,master=root); canvas.get_tk_widget().pack(fill='both',expand=True)
last=0; count=0; rate=0; epoch=time.monotonic(); latest={}; source=''; start=epoch
fields=['seq','ms','ax','ay','az','gx','gy','gz','roll','pitch','temp_c','lat','lon','alt_m','speed_kmh','satellites','gps_fix','tof_mm']
f=open('telemetry.csv','w',newline='',encoding='utf-8'); writer=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore'); writer.writeheader()
def fmt(k):
    v=latest.get(k); return '—' if v is None else str(v)
def tick():
    global last,count,rate,epoch,latest,source
    now=time.monotonic()
    for _ in range(200):
        try: data,addr=sock.recvfrom(4096)
        except BlockingIOError: break
        try:
            d=json.loads(data)
            if not isinstance(d,dict) or d.get('schema')!=1: continue
            if any(d.get(k) is not None and not isinstance(d[k],(int,float)) for k in fields): continue
        except (ValueError,TypeError): continue
        latest=d; source=addr[0]; last=now; count+=1; history.append((now-start,d)); writer.writerow(d)
    if now-epoch>=1: rate=count/(now-epoch); count=0; epoch=now; f.flush()
    online=now-last<2
    status.set(f'{"ONLINE" if online else "OFFLINE"} | {source} | {rate if online else 0:.1f} packets/s')
    info.set(f'GPS fix: {fmt("gps_fix")}   Lat: {fmt("lat")}   Lon: {fmt("lon")}   Satellites: {fmt("satellites")}\nAltitude: {fmt("alt_m")} m   Speed: {fmt("speed_kmh")} km/h   IMU temp: {fmt("temp_c")} °C   ToF: {fmt("tof_mm")} mm' if online else 'No fresh data')
    for ax,group,label in zip(axes,keys,labels):
        ax.clear(); ax.set_title(label); ax.grid(alpha=.25)
        for k in group: ax.plot([x for x,d in history],[d.get(k) if d.get(k) is not None else float('nan') for x,d in history],label=k)
        ax.legend(loc='upper left',fontsize=8)
    canvas.draw_idle(); root.after(200,tick)
def close():
    sock.close(); f.close(); root.destroy()
root.protocol('WM_DELETE_WINDOW',close); tick(); root.mainloop()
