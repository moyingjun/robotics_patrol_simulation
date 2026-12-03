"""Exercise keyboard and focus in Windows Chrome while WSL captures motion."""
import base64
import json
import os
from pathlib import Path
import subprocess
import tempfile
from time import monotonic, sleep
from urllib.request import ProxyHandler, build_opener
from websocket import create_connection

raw=Path(__file__).resolve().parent/"raw"
tag=raw/("keyboard-"+os.environ.get("CLOSEOUT_BROWSER_TAG","verified")+"-client.jsonl")
out=tag.with_name(tag.name.replace("-client.jsonl","-browser.json"))
base="http://127.0.0.1:8848"
http=build_opener(ProxyHandler({}))
steps=[]
chrome=Path(os.environ["ProgramFiles"])/"Google/Chrome/Application/chrome.exe"


def wait_for(test, seconds, reason):
    end=monotonic()+seconds
    while monotonic()<end:
        if result:=test():
            return result
        sleep(.12)
    raise RuntimeError(reason)


class Tab:
    def __init__(self,url):
        self.ws=create_connection(url,timeout=5,suppress_origin=True)
        self.seq=0
        self.events=[]

    def send(self,method,params=None):
        self.seq+=1
        index=self.seq
        self.ws.send(json.dumps({"id":index,"method":method,"params":params or {}}))
        while True:
            reply=json.loads(self.ws.recv())
            if reply.get("id")!=index:
                if reply.get("method") in {"Runtime.exceptionThrown","Log.entryAdded"}:
                    self.events.append(reply)
                continue
            if "error" in reply:
                raise RuntimeError(str(reply["error"]))
            return reply.get("result",{})

    def evaluate(self,script):
        reply=self.send("Runtime.evaluate",{"expression":script,"returnByValue":True})
        if "exceptionDetails" in reply:
            raise RuntimeError(str(reply["exceptionDetails"]))
        return reply.get("result",{}).get("value")

    def key(self,code,pressed=True):
        key,vk={"Space":(" ",32),"KeyW":("w",87)}[code]
        self.send("Input.dispatchKeyEvent",{"type":"rawKeyDown" if pressed else "keyUp",
                  "key":key,"code":code,"windowsVirtualKeyCode":vk})

    def drive(self):
        self.key("Space")
        self.key("KeyW")
        sleep(.9)

    def claim(self):
        stop_at=monotonic()+10
        while monotonic()<stop_at:
            self.evaluate("document.querySelector('#claim').click()")
            sleep(.3)
            if self.evaluate("document.querySelector('#status').textContent")=="已取得键盘控制权":
                return
            sleep(.5)
        raise RuntimeError("keyboard lease did not open")


def run_browser(profile):
    args=[str(chrome),"--headless","--no-first-run","--no-default-browser-check","--disable-background-networking","--no-proxy-server",
          "--remote-debugging-port=0","--window-size=1280,900",f"--user-data-dir={profile}",base+"/drive/"]
    browser=subprocess.Popen(args,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
    tab=None
    try:
        portfile=Path(profile)/"DevToolsActivePort"
        wait_for(portfile.is_file,9,"Chrome DevTools did not start")
        port=int(portfile.read_text().splitlines()[0])
        def list_tabs():
            with http.open(f"http://127.0.0.1:{port}/json/list",timeout=3) as reply:
                return json.load(reply)
        match=wait_for(lambda:next((z for z in list_tabs() if z["url"]==base+"/drive/"),None),8,"drive page missing")
        tab=Tab(match["webSocketDebuggerUrl"])
        tab.send("Page.enable")
        tab.send("Page.navigate",{"url":base+"/drive/"})
        tab.send("Runtime.enable")
        tab.send("Log.enable")
        tab.send("Page.bringToFront")
        wait_for(lambda:tab.evaluate("document.hasFocus() && document.querySelector('#claim') && !document.querySelector('#claim').disabled"),8,"drive UI not ready")
        steps.append("rendered_drive_page")
        (raw/"keyboard-drive.png").write_bytes(base64.b64decode(tab.send("Page.captureScreenshot")["data"]))

        tab.claim()
        tab.key("KeyW")
        sleep(.35)
        tab.key("KeyW",False)
        tab.drive()
        tab.key("Space",False)
        tab.key("KeyW",False)
        wait_for(lambda:tab.evaluate("document.querySelector('#status').textContent")=="控制权已释放",3,"Deadman release not shown")
        steps.append("deadman_press_and_release")

        tab.claim()
        tab.drive()
        tab.send("Network.enable")
        tab.send("Network.emulateNetworkConditions",{"offline":True,"latency":0,"downloadThroughput":0,"uploadThroughput":0})
        sleep(.9)
        tab.send("Network.emulateNetworkConditions",{"offline":False,"latency":0,"downloadThroughput":-1,"uploadThroughput":-1})
        tab.key("Space",False)
        tab.key("KeyW",False)
        steps.append("browser_transport_lost_with_deadman_held")

        tab.claim()
        tab.drive()
        other=tab.send("Target.createTarget",{"url":"about:blank","background":False})["targetId"]
        other_info=wait_for(lambda:next((z for z in list_tabs() if z["id"]==other),None),4,"new tab missing")
        other_tab=Tab(other_info["webSocketDebuggerUrl"])
        try:
            other_tab.send("Page.bringToFront")
            wait_for(lambda:tab.evaluate("!document.hasFocus()"),4,"Chrome did not blur drive page")
            wait_for(lambda:tab.evaluate("document.querySelector('#status').textContent")=="控制权已释放",3,"browser blur did not release")
        finally:
            other_tab.ws.close()
        steps.append("second_tab_focus_released_lease")
        tab.send("Page.bringToFront")
        tab.key("Space",False)
        tab.key("KeyW",False)

        tab.claim()
        tab.drive()
        tab.evaluate("document.querySelector('#stop').click()")
        wait_for(lambda:tab.evaluate("document.querySelector('#status').textContent")=="已提交安全停止",5,"STOP UI acknowledgement missing")
        steps.append("stop_during_keyboard_motion")
        (raw/"keyboard-stop.png").write_bytes(base64.b64decode(tab.send("Page.captureScreenshot")["data"]))
        return {"ok":True,"steps":steps,"title":tab.evaluate("document.title"),"browser_events":tab.events}
    finally:
        if tab:
            tab.ws.close()
        browser.terminate()
        try:
            browser.wait(timeout=5)
        except subprocess.TimeoutExpired:
            browser.kill()
            browser.wait(timeout=5)


try:
    wait_for(lambda:tag.is_file() and tag.stat().st_size,320,"WSL keyboard recorder did not start")
    with tempfile.TemporaryDirectory(prefix="closeout-chrome-",ignore_cleanup_errors=True) as profile:
        result=run_browser(profile)
except Exception as error:
    result={"ok":False,"error":str(error),"steps":steps}
out.write_text(json.dumps(result,ensure_ascii=False,indent=2)+"\n",encoding="utf-8")
print(json.dumps(result,ensure_ascii=True)[:3500])

