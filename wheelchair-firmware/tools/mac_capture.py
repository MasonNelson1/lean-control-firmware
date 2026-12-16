"""Read-only Chrome Web Serial fallback for paired HC-06 without a macOS cu port."""
import datetime as dt
from http.server import BaseHTTPRequestHandler
from socketserver import ThreadingTCPServer
from threading import Lock
from pathlib import Path
import secrets
import subprocess

from chair_tap import HEADER, LOG_DIR

PAGE = """<!doctype html><meta charset=utf-8><title>LEAN telemetry</title>
<style>body{background:#10232b;color:white;font:20px system-ui;max-width:800px;margin:10vh auto;padding:24px}
button{background:#91efcf;color:#10232b;border:none;border-radius:12px;padding:16px;font:inherit}
pre{white-space:pre-wrap;overflow-wrap:anywhere;font-size:15px}</style>
<h1>LEAN · Read-only telemetry</h1><p>Select LEANReciever. Keep this tab open while recording.</p>
<button id="connect">Connect receiver</button><p id="state">Disconnected</p><pre id="last"></pre>
<script>
const button=document.querySelector('button'), statusLine=document.querySelector('#state');
let seen=0, count=0;
setInterval(()=>{if(seen && Date.now()-seen>3000) statusLine.textContent='No recent data'},500);
button.onclick=async()=>{
 button.disabled=true;
 let port,reader;
 try{
  port=await navigator.serial.requestPort();
  await port.open({baudRate:115200,bufferSize:65536});
  reader=port.readable.getReader();
  statusLine.textContent='Waiting for telemetry';
  let buf='',decoder=new TextDecoder();
  while(true){
   const {value,done}=await reader.read();
   if(done) break;
   buf+=decoder.decode(value,{stream:true});
   const end=buf.lastIndexOf('\\n');
   if(buf.length>131072) throw Error('Unexpected input length');
   if(end<0) continue;
   const lines=buf.slice(0,end+1);buf=buf.slice(end+1);
   const response=await fetch('/capture',{method:'POST',headers:{'X-Lean':'TOKEN'},body:lines});
   if(!response.ok) throw Error('Log write failed');
   const n=Number(await response.text());
   if(n){count+=n;seen=Date.now();statusLine.textContent='Receiving · '+count+' lines saved';
    document.querySelector('#last').textContent=lines.trim().slice(-800)}
  }
  statusLine.textContent='Disconnected';
 }catch(e){statusLine.textContent=e.message}
 finally{seen=0;if(reader)reader.releaseLock();if(port?.readable)await port.close().catch(()=>{});button.disabled=false}
};
</script>"""


class LocalServer(ThreadingTCPServer):
    daemon_threads = True

    def __init__(self):
        super().__init__(("127.0.0.1", 0), Capture)
        self.host = f"127.0.0.1:{self.server_address[1]}"
        self.token = secrets.token_hex(24)
        self.lock = Lock()


class Capture(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        if self.path != "/" or self.headers.get("Host") != self.server.host:
            return self.send_error(404)
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Frame-Options", "DENY")
        self.end_headers()
        self.wfile.write(PAGE.replace("TOKEN", self.server.token).encode())

    def do_POST(self):
        if (self.path != "/capture" or self.headers.get("Origin") != "http://" + self.server.host
                or self.headers.get("X-Lean") != self.server.token):
            return self.send_error(403)
        size = self.headers.get("Content-Length", "")
        if not size.isdecimal() or not 0 < int(size) <= 262144:
            return self.send_error(400)
        rows = []
        for raw in self.rfile.read(int(size)).splitlines():
            line = raw.split(b"\0")[-1].decode("ascii", "replace").strip()
            # Calibration failures and profile errors are plain text without DBG.
            if line and line.isprintable() and not line.startswith("BTL "):
                rows.append(dt.datetime.now().strftime("%H:%M:%S.%f")[:-3] + "," + line + "\n")
        with self.server.lock:
            for log in self.server.logs:
                log.writelines(rows)
                log.flush()
        self.send_response(200)
        self.end_headers()
        self.wfile.write(str(len(rows)).encode())


def main():
    folder = Path(LOG_DIR)
    folder.mkdir(exist_ok=True, parents=True)
    path = folder / dt.datetime.now().strftime("%Y-%m-%d-%H%M%S-chrome.csv")
    with LocalServer() as server, path.open("x") as log, (folder / "current.csv").open("w") as current:
        server.logs = (log, current)
        for stream in server.logs:
            stream.write(HEADER + "\n")
            stream.flush()
        print("Recording to", path, flush=True)
        subprocess.run(["open", "-a", "Google Chrome", "http://" + server.host], check=True)
        server.serve_forever()


if __name__ == "__main__":
    main()
