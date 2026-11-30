#!/usr/bin/env python3
"""Local XYZ dashboard. Its API has sensor-display operations only, no robot motion."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
from urllib.parse import urlsplit

from runtime import ROOT
from sensor_monitor import DEFAULT_SENSOR_SOURCE, ForceMonitor, FlowReader


def ports():
    from serial.tools import list_ports
    motor = Path(json.loads((ROOT/'hardware_config.json').read_text())['serial']['motor_port']).resolve()
    return [{'device': p.device, 'description': p.description, 'hwid': p.hwid,
             'protected_motor': Path(p.device).resolve() == motor}
            for p in list_ports.comports()]


def make_server(monitor, flow, port=8765):
    assets = ROOT/'sensor_web'
    class Handler(BaseHTTPRequestHandler):
        def local_host(self):
            host = self.headers.get('Host', '')
            number = self.server.server_address[1]
            return host in (f'127.0.0.1:{number}', f'localhost:{number}')

        def log_message(self, *args):
            pass

        def send(self, code, body, mime='application/json; charset=utf-8'):
            if mime.startswith('application/json'):
                body = json.dumps(body, ensure_ascii=False, allow_nan=False).encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('Content-Security-Policy', "default-src 'self'; script-src 'self'; style-src 'self'; connect-src 'self'; object-src 'none'; frame-ancestors 'none'")
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            if not self.local_host():
                return self.send(403, {'error': '仅允许localhost访问'})
            path = urlsplit(self.path).path
            if path == '/api/state':
                return self.send(200, {'sensor': monitor.snapshot(), 'flow': flow.snapshot()})
            if path == '/api/ports':
                return self.send(200, ports())
            files = {'/': ('index.html', 'text/html; charset=utf-8'),
                     '/app.js': ('app.js', 'text/javascript; charset=utf-8'),
                     '/style.css': ('style.css', 'text/css; charset=utf-8')}
            if path in files:
                name, mime = files[path]
                return self.send(200, (assets/name).read_bytes(), mime)
            self.send(404, {'error': '未找到页面'})

        def do_POST(self):
            if not self.local_host():
                return self.send(403, {'error': '仅允许localhost访问'})
            # No CORS and no cross-origin control of even the sensor serial link.
            origin = self.headers.get('Origin')
            expected = f'http://{self.headers.get("Host")}'
            if origin is not None and origin != expected:
                return self.send(403, {'error': '只接受本机页面的操作'})
            try:
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 <= size <= 4096:
                    return self.send(413, {'error': '请求过大'})
                data = json.loads(self.rfile.read(size) or b'{}')
                if not isinstance(data, dict):
                    raise ValueError('请求需要JSON对象')
                path = urlsplit(self.path).path
                if path == '/api/connect':
                    monitor.start_real(data['port'], data.get('decode', 'gen3'))
                elif path == '/api/demo':
                    monitor.start_demo()
                elif path == '/api/disconnect':
                    monitor.close()
                elif path == '/api/baseline':
                    monitor.capture_baseline()
                elif path == '/api/baseline/clear':
                    monitor.clear_baseline()
                else:
                    return self.send(404, {'error': '此界面没有机械臂、押手或刺手控制接口'})
                self.send(200, {'ok': True})
            except (ValueError, KeyError, RuntimeError, TypeError) as exc:
                self.send(400, {'error': str(exc)})
    return ThreadingHTTPServer(('127.0.0.1', port), Handler)


def main(argv=None):
    parser = argparse.ArgumentParser(description='双片PaXini XYZ实时监测界面；不控制机械臂或电机')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--sensor-source', type=Path, default=DEFAULT_SENSOR_SOURCE)
    parser.add_argument('--flow-log', type=Path)
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--demo', action='store_true', help='明确显示模拟数据，不连接传感器')
    source.add_argument('--sensor-port', help='显式指定真实传感器串口，需同时--live')
    parser.add_argument('--live', action='store_true', help='允许启动时连接指定传感器；不涉及电机')
    parser.add_argument('--decode', choices=('gen3', 'gen4'), default='gen3')
    parser.add_argument('--list', action='store_true', help='只列出串口，不连接设备')
    args = parser.parse_args(argv)
    if args.list:
        print(json.dumps(ports(), ensure_ascii=False, indent=2))
        return
    if args.live != bool(args.sensor_port) or (args.live and args.demo):
        parser.error('真实传感器需同时指定--live和--sensor-port；演示使用--demo')
    if not 0 <= args.port <= 65535:
        parser.error('HTTP端口需要0..65535')
    monitor, flow = ForceMonitor(args.sensor_source), FlowReader(args.flow_log)
    server = make_server(monitor, flow, args.port)
    try:
        if args.demo:
            monitor.start_demo()
        elif args.sensor_port:
            monitor.start_real(args.sensor_port, args.decode)
        print(f'监测界面：http://localhost:{server.server_address[1]}', flush=True)
        print('仅监测两片传感器本体XYZ；无电机控制接口。固定阈值语音为演示台词。', flush=True)
        server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt:
        print('\n关闭监测界面。')
    finally:
        server.server_close()
        monitor.close()


if __name__ == '__main__':
    main()
