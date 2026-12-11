"""Local browser monitor with automatic CSV/raw recording; no motor commands."""
import argparse
import csv
import json
import math
import queue
import threading
import time
import webbrowser
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

FIELDS = 'ms,side,read_ok,status,md,ml,mh,raw,angle_deg,agc,magnitude,rpm,counts,revs,i2c_errors,weak_samples,strong_samples,missing_samples,gaps,condition'.split(',')
CONDITIONS = ('OK', 'I2C_ERROR', 'MAGNET_TIDAK_TERDETEKSI', 'PERINGATAN_ML_MH', 'MAGNET_LEMAH', 'MAGNET_KUAT')


def parse_line(line):
    values = next(csv.reader([line]))
    if len(values) != len(FIELDS) or values[1] not in ('KIRI', 'KANAN'):
        return None
    row = dict(zip(FIELDS, values))
    try:
        for key in FIELDS:
            if key in ('side', 'condition'):
                continue
            value = float(row[key]) if key in ('angle_deg', 'rpm', 'revs') else int(row[key])
            if not math.isfinite(value):
                return None
        if row['condition'] not in CONDITIONS:
            return None
        if any(row[k] not in ('0', '1') for k in ('read_ok', 'md', 'ml', 'mh')):
            return None
        if not 0 <= int(row['status']) <= 255 or not 0 <= int(row['raw']) <= 4095:
            return None
    except (ValueError, OverflowError):
        return None
    return row


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', default='COM9')
    parser.add_argument('--http-port', type=int, default=8766)
    parser.add_argument('--no-browser', action='store_true')
    parser.add_argument('--self-test', action='store_true')
    args = parser.parse_args()
    if args.self_test:
        good = '100,KIRI,1,103,1,0,0,2048,180.00,70,2000,0.00,0,0,0,0,0,0,0,OK'
        assert parse_line(good)['raw'] == '2048'
        for bad in (good.replace('180.00', 'nan'), good.replace('180.00', 'oops'),
                    good.replace(',103,', ',103.5,'), good.replace(',2048,', ',4096,'),
                    ','.join(FIELDS), '# boot'):
            assert parse_line(bad) is None
        assert parse_line(good.replace(',OK', ',MAGNET_LEMAH'))['condition'] == 'MAGNET_LEMAH'
        print('Parser checks passed')
        return

    import serial

    folder = Path(__file__).resolve().parent / 'captures' / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    folder.mkdir(parents=True)
    state = {'info': f'Membuka {args.port}...', 'folder': str(folder), 'rows': {}, 'connected': False}
    lock = threading.Lock()
    commands = queue.Queue()
    stop = threading.Event()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *unused):
            pass

        def reply(self, data, mime, code=200):
            self.send_response(code)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path == '/':
                self.reply(Path(__file__).with_name('monitor.html').read_bytes(), 'text/html; charset=utf-8')
            elif self.path == '/api/state':
                with lock:
                    snapshot = json.loads(json.dumps(state))
                for row in snapshot['rows'].values():
                    row['age_s'] = time.monotonic() - row.pop('received_monotonic')
                self.reply(json.dumps(snapshot).encode(), 'application/json')
            else:
                self.reply(b'Not found', 'text/plain', 404)

        def do_POST(self):
            origin = self.headers.get('Origin')
            if self.path not in ('/api/zero', '/api/stop') or origin != f'http://127.0.0.1:{args.http_port}':
                self.reply(b'Rejected', 'text/plain', 403)
                return
            if self.path == '/api/zero':
                commands.put(b'z\n')
                self.reply(b'{"queued":true}', 'application/json')
            else:
                self.reply(b'{"stopping":true}', 'application/json')
                server.shutdown()

    # Bind before opening serial so a port conflict cannot leave a hidden recorder.
    server = ThreadingHTTPServer(('127.0.0.1', args.http_port), Handler)

    def capture():
        try:
            device = serial.Serial(port=None, baudrate=115200, timeout=.2, write_timeout=1)
            device.dtr = False
            device.rts = False
            device.port = args.port
            with device, (folder / 'raw_serial.log').open('w', encoding='utf-8', buffering=1) as raw, (folder / 'encoder.csv').open('w', newline='', encoding='utf-8') as output:
                writer = csv.writer(output)
                writer.writerow(['host_time'] + FIELDS)
                device.write(b'h\n')
                with lock:
                    state.update(connected=True, info=f'Terhubung {args.port} — rekaman otomatis aktif')
                pending = b''
                while not stop.is_set():
                    while not commands.empty():
                        command = commands.get_nowait()
                        device.write(command)
                        raw.write('# HOST TX ' + command.decode().strip() + '\n')
                    pending += device.read_until(b'\n', 2048)
                    if len(pending) > 8192:
                        pending = b''
                        with lock:
                            state['info'] = 'Baris terlalu panjang; periksa firmware/baud rate.'
                    while b'\n' in pending:
                        line, pending = pending.split(b'\n', 1)
                        line = line.decode('utf-8', errors='replace').strip()
                        raw.write(line + '\n')
                        row = parse_line(line)
                        if row:
                            writer.writerow([datetime.now().astimezone().isoformat()] + [row[k] for k in FIELDS])
                            output.flush()
                            row['received_monotonic'] = time.monotonic()
                            with lock:
                                state['rows'][row['side']] = row
                        elif line.startswith('#'):
                            with lock:
                                state['info'] = line
        except Exception as error:
            with lock:
                state.update(connected=False, info=f'{error}. Tutup dashboard/Serial Monitor yang memakai {args.port}, lalu jalankan ulang monitor.')
        finally:
            with lock:
                state['connected'] = False

    worker = threading.Thread(target=capture, daemon=True)
    worker.start()
    url = f'http://127.0.0.1:{args.http_port}/'
    print(f'Monitor: {url}\nRekaman: {folder}\nCtrl+C di terminal ini untuk berhenti.', flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        worker.join(timeout=2)
        server.server_close()


if __name__ == '__main__':
    main()
