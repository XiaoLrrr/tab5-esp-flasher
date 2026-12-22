#!/usr/bin/env python3
"""
M5Stack Tab5 ESP32 Offline Flasher - USB-C Direct Upload Tool (T5UP Protocol)

Usage:
  1) Upload a single .bin file:
       python tab5_push.py app.bin
       python tab5_push.py app.bin --port COM29 --target sd --dir my_proj

  2) Upload an entire ESP-IDF build folder (auto-parses flasher_args.json):
       python tab5_push.py path/to/build --name lora1280_v1

  3) List or delete stored firmware on Tab5:
       python tab5_push.py --list
       python tab5_push.py --delete /sdcard/firmware/app.bin

  4) Start local browser UI over USB-C (no Wi-Fi switching needed!):
       python tab5_push.py --web
"""

import argparse
import http.server
import json
import os
import socket
import struct
import sys
import threading
import time
import urllib.parse
import urllib.request
import webbrowser
import zlib

# Ensure UTF-8 console output on Windows so Chinese filenames never crash
for _s in (sys.stdout, sys.stderr):
    try:
        if hasattr(_s, "reconfigure"):
            _s.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass


def disable_windows_quick_edit():
    """Disable Windows Console QuickEdit Mode so clicking the CMD window never freezes the server."""
    if os.name != "nt":
        return
    try:
        import ctypes
        kernel32 = ctypes.windll.kernel32
        handle = kernel32.GetStdHandle(-10)  # STD_INPUT_HANDLE
        mode = ctypes.c_uint32()
        if kernel32.GetConsoleMode(handle, ctypes.byref(mode)):
            ENABLE_QUICK_EDIT_MODE = 0x0040
            ENABLE_EXTENDED_FLAGS = 0x0080
            new_mode = (mode.value & ~ENABLE_QUICK_EDIT_MODE) | ENABLE_EXTENDED_FLAGS
            kernel32.SetConsoleMode(handle, new_mode)
    except Exception:
        pass


try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("ERROR: pyserial is required. Install with: pip install pyserial", file=sys.stderr)
    sys.exit(1)

MAGIC_REQ = b"T5UP"
MAGIC_OK  = b"T5OK"
MAGIC_ERR = b"T5ER"

CMD_PING   = 0x01
CMD_LIST   = 0x02
CMD_BEGIN  = 0x03
CMD_DATA   = 0x04
CMD_END    = 0x05
CMD_DELETE = 0x06

CHUNK_SIZE = 4096


def crc32_le(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


class Tab5UsbClient:
    def __init__(self, port: str):
        self.port = port
        self.seq = 0
        self.lock = threading.Lock()
        self.ser = None
        self._open_port(port)

    def _open_port(self, port: str):
        self.close()
        self.port = port
        ser = serial.Serial()
        ser.port = port
        ser.baudrate = 115200
        ser.timeout = 0.2
        ser.write_timeout = 3.0
        # Open WITHOUT pulsing RTS so Tab5 does not reset
        ser.dtr = False
        ser.rts = False
        ser.open()
        ser.dtr = True
        ser.rts = False
        time.sleep(0.05)
        ser.reset_input_buffer()
        self.ser = ser

    def close(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    def reconnect(self, explicit_port: str | None = None) -> str:
        """Close current handle and re-detect / reopen Tab5 serial port."""
        with self.lock:
            self.close()
            time.sleep(0.15)
            port = find_tab5_port(explicit_port or self.port, allow_fallback=True)
            self._open_port(port)
            return self.port

    def _read_exact(self, n: int, timeout_s: float) -> bytes:
        buf = bytearray()
        deadline = time.monotonic() + timeout_s
        while len(buf) < n:
            if time.monotonic() > deadline:
                raise TimeoutError(f"Timeout reading {n} bytes (got {len(buf)})")
            chunk = self.ser.read(n - len(buf))
            if chunk:
                buf.extend(chunk)
        return bytes(buf)

    def _wait_resp(self, expected_cmd: int, expected_seq: int, timeout_s: float):
        win = bytearray(4)
        deadline = time.monotonic() + timeout_s
        while True:
            if time.monotonic() > deadline:
                raise TimeoutError("Timeout waiting for Tab5 response")
            b = self.ser.read(1)
            if not b:
                continue
            win[0], win[1], win[2], win[3] = win[1], win[2], win[3], b[0]
            if win == MAGIC_OK or win == MAGIC_ERR:
                is_ok = (win == MAGIC_OK)
                hdr = self._read_exact(4, max(0.5, deadline - time.monotonic()))
                cmd, seq, plen = struct.unpack("<BBH", hdr)
                payload = self._read_exact(plen, max(1.0, deadline - time.monotonic())) if plen > 0 else b""
                crc_raw = self._read_exact(4, max(0.5, deadline - time.monotonic()))
                exp_crc = struct.unpack("<I", crc_raw)[0]
                calc_crc = crc32_le(hdr + payload)
                if calc_crc != exp_crc:
                    raise RuntimeError(f"Response CRC mismatch (got {calc_crc:#x}, exp {exp_crc:#x})")
                if cmd == expected_cmd and seq == expected_seq:
                    return is_ok, payload

    def send_cmd(self, cmd: int, payload: bytes = b"", timeout_s: float = 5.0, retries: int = 3):
        last_err = None
        for attempt in range(retries):
            if self.ser is None or not self.ser.is_open:
                self._open_port(self.port)
            self.seq = (self.seq + 1) & 0xFF
            seq = self.seq
            hdr = struct.pack("<BBH", cmd, seq, len(payload))
            crc = struct.pack("<I", crc32_le(hdr + payload))
            frame = MAGIC_REQ + hdr + payload + crc
            try:
                self.ser.reset_input_buffer()
                self.ser.write(frame)
                self.ser.flush()
                ok, resp = self._wait_resp(cmd, seq, timeout_s)
                if not ok:
                    raise RuntimeError(resp.decode("utf-8", "replace"))
                return resp
            except (serial.SerialException, OSError) as e:
                last_err = e
                # Serial port likely dropped / Tab5 rebooted: try reopening
                try:
                    self.close()
                    time.sleep(0.25)
                    new_port = find_tab5_port(self.port, allow_fallback=True)
                    self._open_port(new_port)
                except Exception:
                    time.sleep(0.2)
            except Exception as e:
                last_err = e
                if attempt + 1 < retries:
                    time.sleep(0.1)
        raise RuntimeError(f"CMD 0x{cmd:02X} failed: {last_err}")

    def ping(self) -> dict:
        with self.lock:
            raw = self.send_cmd(CMD_PING, b"", timeout_s=2.0, retries=2)
            return json.loads(raw.decode("utf-8"))

    def list_firmware(self, lock_timeout: float | None = None) -> dict | None:
        if lock_timeout is None:
            self.lock.acquire()
            acquired = True
        else:
            acquired = self.lock.acquire(timeout=lock_timeout)
        if not acquired:
            return None
        try:
            raw = self.send_cmd(CMD_LIST, b"", timeout_s=3.0)
            return json.loads(raw.decode("utf-8"))
        finally:
            self.lock.release()

    def delete_path(self, path: str):
        with self.lock:
            self.send_cmd(CMD_DELETE, path.encode("utf-8"), timeout_s=5.0)

    def upload_bytes(self, data: bytes, name: str, target: str = "sd", folder: str = "",
                     progress_cb=None, phase_cb=None) -> dict:
        with self.lock:
            total = len(data)
            full_crc = crc32_le(data)
            meta = json.dumps({
                "target": target,
                "dir": folder,
                "name": name,
                "size": total,
                "crc32": full_crc,
            }, ensure_ascii=False).encode("utf-8")

            t0 = time.monotonic()
            if phase_cb:
                phase_cb("begin", 0, total, 0.0)
            self.send_cmd(CMD_BEGIN, meta, timeout_s=5.0)

            off = 0
            while off < total:
                chunk = data[off:off + CHUNK_SIZE]
                payload = struct.pack("<I", off) + chunk
                self.send_cmd(CMD_DATA, payload, timeout_s=5.0, retries=3)
                off += len(chunk)
                elapsed = time.monotonic() - t0
                if progress_cb:
                    progress_cb(off, total, elapsed)
                if phase_cb:
                    phase_cb("transfer", off, total, elapsed)

            # END checks full CRC32 and flushes PSRAM -> microSD / internal flash
            if phase_cb:
                phase_cb("verify_write", total, total, time.monotonic() - t0)
            end_timeout = max(25.0, (total / (256.0 * 1024.0)) + 15.0)
            raw = self.send_cmd(CMD_END, b"", timeout_s=end_timeout, retries=1)
            res = json.loads(raw.decode("utf-8"))
            if phase_cb:
                phase_cb("done", total, total, time.monotonic() - t0)
            return res


def find_tab5_port(explicit_port: str | None = None, allow_fallback: bool = False) -> str:
    if explicit_port and not allow_fallback:
        return explicit_port

    candidates = []
    if explicit_port:
        candidates.append(explicit_port)
    for p in serial.tools.list_ports.comports():
        if p.vid == 0x303A and p.pid == 0x1001 and p.device not in candidates:
            candidates.append(p.device)
    if not candidates:
        candidates = [p.device for p in serial.tools.list_ports.comports()]

    for dev in candidates:
        c = None
        try:
            c = Tab5UsbClient(dev)
            info = c.ping()
            if info.get("device") == "Tab5-ESP-Flasher":
                c.close()
                return dev
        except Exception:
            pass
        finally:
            if c:
                c.close()

    raise RuntimeError("未检测到 Tab5 烧录器 USB-C 串口。请确认 USB-C 已连接、Tab5 已开机且未被串口监视器占用。")


def upload_path(client: Tab5UsbClient, local_path: str, target: str, folder: str):
    if os.path.isdir(local_path):
        args_file = os.path.join(local_path, "flasher_args.json")
        if os.path.isfile(args_file):
            bundle_name = folder or os.path.basename(os.path.normpath(local_path))
            if bundle_name.lower() == "build":
                parent = os.path.basename(os.path.dirname(os.path.abspath(local_path)))
                bundle_name = parent or "esp_bundle"
            with open(args_file, "r", encoding="utf-8") as f:
                meta = json.load(f)
            files_to_send = [("flasher_args.json", args_file)]
            for _off, rel in meta.get("flash_files", {}).items():
                full = os.path.join(local_path, rel)
                if os.path.isfile(full):
                    files_to_send.append((os.path.basename(rel), full))
            print(f"[BUNDLE] Uploading ESP-IDF bundle '{bundle_name}' ({len(files_to_send)} files)...")
            for remote_name, src in files_to_send:
                _upload_single_file(client, src, remote_name, target, bundle_name)
        else:
            bundle_name = folder or os.path.basename(os.path.normpath(local_path))
            bins = [fn for fn in sorted(os.listdir(local_path)) if fn.lower().endswith((".bin", ".json"))]
            if not bins:
                raise RuntimeError(f"No .bin or .json files in {local_path}")
            for fn in bins:
                _upload_single_file(client, os.path.join(local_path, fn), fn, target, bundle_name)
    elif os.path.isfile(local_path):
        _upload_single_file(client, local_path, os.path.basename(local_path), target, folder)
    else:
        raise FileNotFoundError(f"Path not found: {local_path}")


def _upload_single_file(client: Tab5UsbClient, src: str, remote_name: str, target: str, folder: str):
    with open(src, "rb") as f:
        data = f.read()

    def on_prog(done, total, elapsed):
        pct = (done * 100.0 / total) if total else 100.0
        spd = (done / 1024.0 / elapsed) if elapsed > 0.05 else 0.0
        sys.stdout.write(f"\r  -> {remote_name}: {pct:5.1f}% ({done//1024}/{total//1024} KB, {spd:5.1f} KB/s)")
        sys.stdout.flush()

    t0 = time.monotonic()
    res = client.upload_bytes(data, remote_name, target=target, folder=folder, progress_cb=on_prog)
    dt = time.monotonic() - t0
    spd = (len(data) / 1024.0 / dt) if dt > 0.01 else 0.0
    print(f"\r  [OK] {remote_name} -> {res.get('path')} ({len(data)//1024} KB in {dt:.2f}s, {spd:.1f} KB/s)   ")


LOCAL_WEB_HTML = r"""<!doctype html><html lang='zh-CN'><head><meta charset='utf-8'>
<meta name='viewport' content='width=device-width,initial-scale=1'>
<title>Tab5 USB-C 直传工作台</title>
<style>
*{box-sizing:border-box;}
body{font-family:system-ui,-apple-system,"Segoe UI","Microsoft YaHei",sans-serif;background:#0f172a;color:#e2e8f0;margin:0;padding:20px;}
.wrap{max-width:900px;margin:0 auto;}
h1{font-size:22px;margin:0 0 6px;color:#38bdf8;}
.sub{color:#94a3b8;font-size:13px;margin-bottom:16px;display:flex;gap:12px;align-items:center;flex-wrap:wrap;}
.card{background:#1e293b;border:1px solid #334155;border-radius:12px;padding:16px;margin-bottom:16px;}
.row{display:flex;gap:10px;flex-wrap:wrap;align-items:center;margin-bottom:10px;}
input,select,button{border-radius:8px;border:1px solid #475569;padding:9px 12px;font-size:14px;}
input,select{background:#0f172a;color:#f8fafc;}
button{background:#0284c7;color:#fff;border:none;cursor:pointer;font-weight:600;}
button:hover{background:#0369a1;} button:disabled{opacity:.45;cursor:not-allowed;}
button.danger{background:#dc2626;} button.danger:hover{background:#b91c1c;}
button.sec{background:#475569;} button.sec:hover{background:#334155;}
.drop{border:2px dashed #475569;border-radius:10px;padding:18px;text-align:center;color:#94a3b8;margin-bottom:12px;transition:.15s;cursor:pointer;}
.drop.over{border-color:#38bdf8;background:#0f172a;color:#e2e8f0;}
.prog{height:16px;background:#0f172a;border-radius:8px;overflow:hidden;margin-top:8px;border:1px solid #334155;}
.bar{height:100%;width:0%;background:linear-gradient(90deg,#0ea5e9,#22c55e);transition:width .12s linear;}
.bar.err{background:#ef4444;}
table{width:100%;border-collapse:collapse;font-size:14px;}
th,td{padding:8px;border-bottom:1px solid #334155;text-align:left;word-break:break-all;}
.tag{display:inline-block;padding:2px 7px;border-radius:5px;font-size:12px;font-weight:600;}
.tag.sd{background:#166534;color:#bbf7d0;} .tag.int{background:#1d4ed8;color:#bfdbfe;} .tag.dump{background:#6b21a8;color:#f3e8ff;margin-left:4px;}
.msg{font-size:13px;color:#38bdf8;margin-top:8px;min-height:20px;}
.msg.ok{color:#4ade80;} .msg.err{color:#f87171;}
</style></head><body><div class='wrap'>
<h1>M5Stack Tab5 USB-C 直传上传器（免切 Wi-Fi / 不断网）</h1>
<div class='sub'>
  <span id='stor'>连接 Tab5 中...</span>
  <button class='sec' style='padding:4px 10px;font-size:12px' onclick='reconnectPort()'>重新连接 Tab5</button>
</div>
<div class='card'>
  <h3 style='margin:0 0 10px'>1. 选择或拖拽固件通过 USB-C 线直传</h3>
  <div class='row'>
    <label>目标存储:</label>
    <select id='target'>
      <option value='sd'>microSD (/sdcard/firmware)</option>
      <option value='int'>内部 Flash (/internal/firmware)</option>
    </select>
    <input id='dir' placeholder='可选项目文件夹名（多段固件必填，单bin可留空）' style='flex:1;min-width:240px'>
  </div>
  <div id='drop' class='drop' onclick="document.getElementById('files').click()">
    点击这里选择 .bin / .json 固件，或直接把文件拖进此虚线框
  </div>
  <div class='row'>
    <input id='files' type='file' multiple style='flex:1'>
    <button id='btn' onclick='uploadAll()'>USB-C 极速上传</button>
  </div>
  <div class='prog'><div class='bar' id='bar'></div></div>
  <div class='msg' id='msg'>就绪</div>
</div>
<div class='card'>
  <div class='row' style='justify-content:space-between;margin-bottom:8px'>
    <h3 style='margin:0'>2. Tab5 已有固件列表</h3>
    <button class='sec' id='btnRef' onclick='loadList()'>刷新列表</button>
  </div>
  <table>
    <thead><tr><th>固件名</th><th>存储</th><th>类型 / 段数</th><th>大小</th><th>操作</th></tr></thead>
    <tbody id='tbody'></tbody>
  </table>
</div></div>
<script>
let selectedFiles = [];
let uploading = false;

function setMsg(text, cls){
  const el = document.getElementById('msg');
  el.textContent = text;
  el.className = 'msg' + (cls ? (' ' + cls) : '');
}

const dropEl = document.getElementById('drop');
const fileInp = document.getElementById('files');
fileInp.addEventListener('change', () => {
  selectedFiles = Array.from(fileInp.files || []);
  if(selectedFiles.length){
    dropEl.textContent = '已选择 ' + selectedFiles.length + ' 个文件：' + selectedFiles.map(f => f.name).join(', ');
  }
});
dropEl.addEventListener('dragover', e => { e.preventDefault(); dropEl.classList.add('over'); });
dropEl.addEventListener('dragleave', () => dropEl.classList.remove('over'));
dropEl.addEventListener('drop', e => {
  e.preventDefault();
  dropEl.classList.remove('over');
  selectedFiles = Array.from(e.dataTransfer.files || []);
  if(selectedFiles.length){
    dropEl.textContent = '已拖入 ' + selectedFiles.length + ' 个文件：' + selectedFiles.map(f => f.name).join(', ');
    setMsg('已选中 ' + selectedFiles.length + ' 个文件，点击「USB-C 极速上传」开始传输', '');
  }
});

async function loadList(){
  const stor = document.getElementById('stor');
  try{
    const r = await fetch('/api/list', {cache:'no-store'});
    const d = await r.json();
    if(!r.ok) throw new Error(d.error || ('HTTP ' + r.status));
    if(d.busy){
      stor.textContent = 'USB 串口: ' + d.port + '（正在传输中...）';
      return;
    }
    stor.textContent =
      'USB 串口: ' + d.port + '  |  ' +
      (d.sd_mounted ? ('SD卡剩余: ' + d.sd_free_mb + '/' + d.sd_total_mb + ' MB') : '未插SD卡') +
      '  |  内部剩余: ' + d.int_free_kb + '/' + d.int_total_kb + ' KB';
    if(!d.sd_mounted) document.getElementById('target').value = 'int';

    const tb = document.getElementById('tbody');
    tb.innerHTML = '';
    const items = d.items || [];
    if(!items.length){
      const tr = document.createElement('tr');
      const td = document.createElement('td');
      td.colSpan = 5;
      td.style.color = '#94a3b8';
      td.textContent = '暂无固件，请在上方上传 .bin 或 ESP-IDF 固件文件。';
      tr.appendChild(td);
      tb.appendChild(tr);
      return;
    }
    for(const f of items){
      const tr = document.createElement('tr');

      const tdName = document.createElement('td');
      const b = document.createElement('b');
      b.textContent = f.name;
      tdName.appendChild(b);

      const tdSrc = document.createElement('td');
      const sp = document.createElement('span');
      sp.className = 'tag ' + (f.source === 'SD' ? 'sd' : 'int');
      sp.textContent = f.source;
      tdSrc.appendChild(sp);
      if(f.dumped){
        const dp = document.createElement('span');
        dp.className = 'tag dump';
        dp.textContent = 'DUMP';
        tdSrc.appendChild(dp);
      }

      const tdType = document.createElement('td');
      tdType.textContent = f.type + ' (' + f.segs + ')';

      const tdSize = document.createElement('td');
      tdSize.textContent = (f.size / 1024).toFixed(1) + ' KB';

      const tdOp = document.createElement('td');
      const btn = document.createElement('button');
      btn.className = 'danger';
      btn.textContent = '删除';
      btn.addEventListener('click', () => delItem(f.path, f.name));
      tdOp.appendChild(btn);

      tr.appendChild(tdName);
      tr.appendChild(tdSrc);
      tr.appendChild(tdType);
      tr.appendChild(tdSize);
      tr.appendChild(tdOp);
      tb.appendChild(tr);
    }
  }catch(e){
    stor.textContent = '连接异常: ' + e.message;
    setMsg('读取 Tab5 列表失败: ' + e.message + '（可点击上方「重新连接 Tab5」）', 'err');
  }
}

async function reconnectPort(){
  if(uploading) return;
  setMsg('正在重新扫描并连接 Tab5 USB-C...', '');
  try{
    const r = await fetch('/api/reconnect', {method:'POST'});
    const d = await r.json();
    if(!r.ok) throw new Error(d.error || ('HTTP ' + r.status));
    setMsg('已重新连接到 ' + d.port, 'ok');
    await loadList();
  }catch(e){
    setMsg('重连失败: ' + e.message, 'err');
  }
}

async function uploadSingleFile(file, idx, totalFiles, target, dir){
  const bar = document.getElementById('bar');
  bar.classList.remove('err');
  bar.style.width = '1%';

  const url = '/api/upload?target=' + encodeURIComponent(target)
            + '&dir=' + encodeURIComponent(dir)
            + '&name=' + encodeURIComponent(file.name);

  let stopPoll = false;
  const pollLoop = (async () => {
    while(!stopPoll){
      try{
        const pr = await fetch('/api/progress', {cache:'no-store'});
        if(pr.ok){
          const p = await pr.json();
          if(p.active || p.phase === 'done'){
            const prefix = '(' + (idx + 1) + '/' + totalFiles + ') ' + file.name + ' — ';
            if(p.phase === 'recv_browser'){
              bar.style.width = Math.max(2, Math.min(8, p.pct * 0.08)).toFixed(1) + '%';
              setMsg(prefix + '正在读取本地文件到上传服务...', '');
            } else if(p.phase === 'begin'){
              bar.style.width = '8%';
              setMsg(prefix + '通知 Tab5 分配 PSRAM 缓存...', '');
            } else if(p.phase === 'transfer'){
              const uiPct = 8 + p.pct * 0.87;
              bar.style.width = uiPct.toFixed(1) + '%';
              setMsg(prefix + 'USB-C 实时传输 ' + p.pct.toFixed(1) + '% ('
                     + (p.done/1024).toFixed(0) + '/' + (p.total/1024).toFixed(0)
                     + ' KB, ' + p.kbps.toFixed(0) + ' KB/s)', '');
            } else if(p.phase === 'verify_write'){
              bar.style.width = '97%';
              setMsg(prefix + '传输完成，Tab5 正在 CRC32 校验并写入 SD 卡...', '');
            }
          }
        }
      }catch(_e){}
      await new Promise(res => setTimeout(res, 150));
    }
  })();

  try{
    const r = await fetch(url, {method:'POST', body:file});
    const text = await r.text();
    let d;
    try{ d = JSON.parse(text); } catch(_){ throw new Error(text || ('HTTP ' + r.status)); }
    if(!r.ok) throw new Error(d.error || text || ('HTTP ' + r.status));
    bar.style.width = '100%';
    return d;
  } finally {
    stopPoll = true;
    await pollLoop;
  }
}

async function uploadAll(){
  if(uploading) return;
  const files = selectedFiles.length ? selectedFiles : Array.from(fileInp.files || []);
  const btn = document.getElementById('btn');
  const bar = document.getElementById('bar');
  if(!files.length){ setMsg('请先选择或拖入固件文件', 'err'); return; }

  uploading = true;
  btn.disabled = true;
  const target = document.getElementById('target').value;
  const dir = document.getElementById('dir').value.trim();

  try{
    let lastRes = null;
    for(let i = 0; i < files.length; i++){
      lastRes = await uploadSingleFile(files[i], i, files.length, target, dir);
    }
    const lastName = files[files.length - 1].name;
    const sec = lastRes && lastRes.ms ? (lastRes.ms / 1000).toFixed(2) : '?';
    const kb = lastRes && lastRes.bytes ? (lastRes.bytes / 1024).toFixed(1) : '?';
    setMsg('上传成功！共 ' + files.length + ' 个文件（最后: ' + lastName + ', ' + kb + ' KB, ' + sec + 's），Tab5 屏幕已自动刷新。', 'ok');
    fileInp.value = '';
    selectedFiles = [];
    dropEl.textContent = '点击这里选择 .bin / .json 固件，或直接把文件拖进此虚线框';
    await loadList();
  }catch(e){
    bar.classList.add('err');
    setMsg('上传失败: ' + e.message, 'err');
  }finally{
    uploading = false;
    btn.disabled = false;
  }
}

async function delItem(path, name){
  if(uploading) return;
  if(!confirm('确认删除固件「' + name + '」？')) return;
  try{
    const r = await fetch('/api/delete?path=' + encodeURIComponent(path), {method:'DELETE'});
    const d = await r.json();
    if(!r.ok) throw new Error(d.error || ('HTTP ' + r.status));
    setMsg('已删除: ' + name, 'ok');
    await loadList();
  }catch(e){
    setMsg('删除失败: ' + e.message, 'err');
  }
}

loadList();
</script></body></html>"""


def _check_existing_web_server(host: str, port: int) -> bool:
    try:
        url = f"http://{host}:{port}/api/health"
        with urllib.request.urlopen(url, timeout=0.6) as r:
            if r.status == 200:
                info = json.loads(r.read().decode("utf-8"))
                return info.get("service") == "tab5-usb-uploader"
    except Exception:
        pass
    return False


def _pick_free_port(host: str, preferred: int) -> int:
    for p in (preferred, preferred + 1, preferred + 2, 0):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            try:
                s.bind((host, p))
                return s.getsockname()[1]
            except OSError:
                continue
    return preferred


def run_local_web(client: Tab5UsbClient, host: str = "127.0.0.1", port: int = 8788, open_browser: bool = True):
    prog_lock = threading.Lock()
    prog_state = {
        "active": False,
        "phase": "idle",
        "name": "",
        "done": 0,
        "total": 0,
        "pct": 0.0,
        "kbps": 0.0,
        "elapsed_s": 0.0,
        "error": "",
    }

    def set_prog(**kw):
        with prog_lock:
            prog_state.update(kw)

    def get_prog():
        with prog_lock:
            return dict(prog_state)

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def _send_json(self, code: int, obj):
            body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            u = urllib.parse.urlparse(self.path)
            if u.path == "/":
                body = LOCAL_WEB_HTML.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif u.path == "/api/health":
                p = get_prog()
                self._send_json(200, {
                    "service": "tab5-usb-uploader",
                    "port": client.port,
                    "busy": p["active"],
                })
            elif u.path == "/api/progress":
                self._send_json(200, get_prog())
            elif u.path == "/api/list":
                try:
                    info = client.list_firmware(lock_timeout=0.5)
                    if info is None:
                        self._send_json(200, {"busy": True, "port": client.port})
                    else:
                        info["port"] = client.port
                        self._send_json(200, info)
                except Exception as e:
                    self._send_json(500, {"error": str(e)})
            else:
                self.send_error(404)

        def do_POST(self):
            u = urllib.parse.urlparse(self.path)
            if u.path == "/api/reconnect":
                if get_prog()["active"]:
                    self._send_json(409, {"error": "正在传输固件，请等待完成后重连"})
                    return
                try:
                    new_port = client.reconnect()
                    self._send_json(200, {"ok": True, "port": new_port})
                except Exception as e:
                    self._send_json(500, {"error": str(e)})
                return

            if u.path != "/api/upload":
                self.send_error(404)
                return

            with prog_lock:
                if prog_state["active"]:
                    self._send_json(409, {"error": "已有文件正在上传中，请稍候"})
                    return
                prog_state.update({
                    "active": True,
                    "phase": "recv_browser",
                    "name": "",
                    "done": 0,
                    "total": 0,
                    "pct": 0.0,
                    "kbps": 0.0,
                    "elapsed_s": 0.0,
                    "error": "",
                })

            qs = urllib.parse.parse_qs(u.query)
            target = qs.get("target", ["sd"])[0]
            folder = qs.get("dir", [""])[0]
            name = qs.get("name", [""])[0]
            clen = int(self.headers.get("Content-Length", "0"))
            set_prog(name=name, total=clen)

            try:
                # Stream-read body from browser in 64 KB chunks
                buf = bytearray()
                rem = clen
                while rem > 0:
                    chunk = self.rfile.read(min(65536, rem))
                    if not chunk:
                        raise RuntimeError("浏览器连接中断，文件读取不完整")
                    buf.extend(chunk)
                    rem -= len(chunk)
                    pct = (len(buf) * 100.0 / clen) if clen else 100.0
                    set_prog(done=len(buf), pct=pct)
                data = bytes(buf)

                def on_phase(phase, done, total, elapsed):
                    pct = (done * 100.0 / total) if total else 100.0
                    kbps = (done / 1024.0 / elapsed) if elapsed > 0.05 else 0.0
                    set_prog(phase=phase, done=done, total=total, pct=pct, kbps=kbps, elapsed_s=elapsed)

                res = client.upload_bytes(data, name, target=target, folder=folder, phase_cb=on_phase)
                set_prog(active=False, phase="done", done=len(data), total=len(data), pct=100.0)
                print(f"  [WEB-UP OK] {name} -> {res.get('path')} ({len(data)//1024} KB, {res.get('ms', 0)/1000:.2f}s)")
                self._send_json(200, res)
            except Exception as e:
                set_prog(active=False, phase="error", error=str(e))
                print(f"  [WEB-UP ERR] {name}: {e}")
                self._send_json(500, {"error": str(e)})

        def do_DELETE(self):
            u = urllib.parse.urlparse(self.path)
            if u.path != "/api/delete":
                self.send_error(404)
                return
            qs = urllib.parse.parse_qs(u.query)
            path = qs.get("path", [""])[0]
            try:
                client.delete_path(path)
                self._send_json(200, {"ok": True})
            except Exception as e:
                self._send_json(500, {"error": str(e)})

    actual_port = _pick_free_port(host, port)
    httpd = http.server.ThreadingHTTPServer((host, actual_port), Handler)
    url = f"http://{host}:{actual_port}/"
    print(f"Tab5 USB-C Local Web Uploader running on {url} (connected to {client.port})")
    print("Keep this window open while uploading. Press Ctrl+C to stop.")
    if open_browser:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()


def main():
    disable_windows_quick_edit()

    ap = argparse.ArgumentParser(description="Upload firmware directly to M5Stack Tab5 over USB-C")
    ap.add_argument("paths", nargs="*", help="Local .bin file(s) or ESP-IDF build folder(s) to upload")
    ap.add_argument("-p", "--port", default=None, help="Serial port (e.g. COM29). Auto-detected if omitted.")
    ap.add_argument("-t", "--target", choices=["sd", "int"], default="sd", help="Target storage: sd (default) or int")
    ap.add_argument("-d", "--dir", "--name", dest="folder", default="", help="Optional subfolder inside firmware/")
    ap.add_argument("--list", action="store_true", help="List firmware currently stored on Tab5")
    ap.add_argument("--delete", default=None, help="Delete a firmware path on Tab5")
    ap.add_argument("--web", action="store_true", help="Launch local web uploader over USB-C (http://127.0.0.1:8788)")
    ap.add_argument("--web-port", type=int, default=8788, help="Local web server port (default 8788)")
    ap.add_argument("--no-browser", action="store_true", help="Do not auto-open browser in --web mode")
    args = ap.parse_args()

    # If --web is requested and our web uploader is ALREADY running on web-port, reuse it cleanly!
    if args.web and _check_existing_web_server("127.0.0.1", args.web_port):
        url = f"http://127.0.0.1:{args.web_port}/"
        print(f"Tab5 USB-C Web Uploader is already running at {url}, opening browser...")
        if not args.no_browser:
            webbrowser.open(url)
        return

    port = find_tab5_port(args.port)
    client = Tab5UsbClient(port)
    try:
        info = client.ping()
        sd_str = f"SD {info['sd_free_mb']}/{info['sd_total_mb']}MB free" if info.get("sd_mounted") else "SD None"
        print(f"[Tab5 @ {port}] {sd_str} | INT {info.get('int_free_kb')}/{info.get('int_total_kb')}KB | FW={info.get('fw_count')}")

        if args.web:
            run_local_web(client, port=args.web_port, open_browser=not args.no_browser)
            return

        if args.delete:
            client.delete_path(args.delete)
            print(f"[OK] Deleted {args.delete}")

        for p in args.paths:
            upload_path(client, p, args.target, args.folder)

        if args.list or (not args.paths and not args.delete):
            lst = client.list_firmware()
            items = lst.get("items", [])
            print(f"\nStored firmware ({len(items)}):")
            for it in items:
                print(f"  [{it['source']}] {it['name']:32s}  {it['type']:10s} ({it['segs']} seg)  {it['size']//1024:6d} KB  {it['path']}")
    finally:
        client.close()


if __name__ == "__main__":
    main()
