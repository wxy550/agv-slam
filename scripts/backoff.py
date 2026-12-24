import time, json, urllib.request, threading, sys
B="http://127.0.0.1:8080"
def http(p):
    try: urllib.request.urlopen(B+p, timeout=2).read(); return True
    except Exception: return False
def get():
    try: return json.loads(urllib.request.urlopen(B+"/status", timeout=2).read())
    except Exception: return {}
dur=float(sys.argv[1]); d=sys.argv[2] if len(sys.argv)>2 else "back"
stop=False
def keep():
    while not stop:
        http("/drive?v=-1&h=0" if d=="back" else "/drive?v=1&h=0")
        time.sleep(0.2)
t=threading.Thread(target=keep, daemon=True); t.start()
time.sleep(0.5); t0=time.time()
while time.time()-t0 < dur:
    s=get(); print("  spd=%4d volt=%d" % (s.get("spd",0), s.get("volt",0)), flush=True)
    time.sleep(0.8)
stop=True; time.sleep(0.3); http("/cmd?c=stop")
