"""Regression checks for preview bandwidth, capacity, and browser reconnects."""

import http.client
from concurrent.futures import ThreadPoolExecutor
import json
import shutil
import socket
import subprocess
import threading
import time
import unittest
from unittest.mock import patch
from urllib.parse import urlencode

from view_camera_test import view_camera


class PreviewLimitsTest(unittest.TestCase):
    def test_camera_switch_reuses_page_slot_and_late_close_keeps_replacement(self):
        streams = view_camera.CameraStreams('/test/image', max_previews=3)
        wrist = '/camera/left_wrist_rgb/image_raw/compressed'
        streams.discover([wrist])
        server = view_camera.CameraWebServer(streams, port=0)
        server.start()
        clients, responses = [], []

        def connect(preview_id, topic=streams.default_topic, ip='192.0.2.127'):
            client = http.client.HTTPConnection(*server.address, timeout=3)
            clients.append(client)
            query = urlencode({'topic': topic, 'preview_id': preview_id})
            client.request('GET', '/stream.mjpg?' + query,
                           headers={'X-Sim2Real-Viewer-IP': ip})
            response = client.getresponse()
            responses.append(response)
            return response

        try:
            # Separate windows on the same device still consume separate slots.
            for preview_id in ['one', 'two', 'three']:
                assert connect(preview_id).status == 200
            # Neither a fourth window nor the same ID from another IP can evict one.
            assert connect('four').status == 429
            assert connect('two', ip='192.0.2.76').status == 429
            for topic in [wrist, streams.default_topic, wrist]:
                # Keep old responses open: the browser and proxy may release them late.
                assert connect('two', topic).status == 200
                assert streams.client_count() == 3
            frames = streams.frames(wrist)
            frames.update(b'\xff\xd8\xffwrist\xff\xd9')
            assert connect('two', wrist).status == 200
            assert streams.frames(wrist) is frames
            # Old handlers finish their frame waits and call close after replacement.
            time.sleep(1.2)
            assert streams.client_count() == 3
            assert streams.client_count(wrist) == 1
            assert streams.viewers()['preview_clients'] == [
                {'ip': '192.0.2.127', 'count': 3}]
            assert connect('four').status == 429
        finally:
            for response in responses:
                response.close()
            for client in clients:
                client.close()
            server.close()

    def test_preview_capacity_is_atomic_and_shared_across_topics(self):
        streams = view_camera.CameraStreams('/test/image', max_previews=3)
        topics = ['/camera/a', '/camera/b']
        streams.discover(topics)
        barrier = threading.Barrier(12)

        def open_preview(index):
            barrier.wait()
            topic = topics[index % 2]
            try:
                streams.open(topic, '192.0.2.127')
                return topic
            except view_camera.PreviewCapacityError:
                return None

        with ThreadPoolExecutor(max_workers=12) as pool:
            accepted = [topic for topic in pool.map(open_preview, range(12)) if topic]
        assert len(accepted) == 3
        assert streams.viewers() == {'preview_clients_total': 3, 'preview_client_limit': 3,
            'preview_clients': [{'ip': '192.0.2.127', 'count': 3}]}
        for topic in accepted:
            streams.close(topic, '192.0.2.127')
        assert streams.viewers()['preview_clients'] == []
        assert not streams.active()
        streams.open(topics[0], '192.0.2.76')
        assert streams.viewers()['preview_clients'] == [{'ip': '192.0.2.76', 'count': 1}]


    def test_http_preview_capacity_ip_counts_and_disconnect_release(self):
        streams = view_camera.CameraStreams('/test/image', max_previews=3)
        server = view_camera.CameraWebServer(streams, port=0)
        server.start()
        clients, responses = [], []
        try:
            for ip in ['192.0.2.127', '192.0.2.127', '192.0.2.76']:
                client = http.client.HTTPConnection(*server.address, timeout=3)
                clients.append(client)
                client.request('GET', '/stream.mjpg', headers={'X-Sim2Real-Viewer-IP': ip})
                response = client.getresponse()
                responses.append(response)
                assert response.status == 200
            client = http.client.HTTPConnection(*server.address, timeout=3)
            clients.append(client)
            client.request('GET', '/stream.mjpg')
            response = client.getresponse()
            assert response.status == 429
            response.read()
            client.request('GET', '/status.json', headers={'X-Sim2Real-Viewer-IP': '192.0.2.76'})
            status = json.load(client.getresponse())
            assert status['viewer_ip'] == '192.0.2.76'
            assert status['preview_clients_total'] == 3
            assert status['preview_clients'] == [
                {'ip': '192.0.2.127', 'count': 2}, {'ip': '192.0.2.76', 'count': 1}]
            responses[0].close()
            clients[0].close()
            deadline = time.monotonic() + 3
            while server.stream_client_count == 3 and time.monotonic() < deadline:
                time.sleep(.01)
            assert server.stream_client_count == 2
            client.request('GET', '/stream.mjpg')
            response = client.getresponse()
            responses.append(response)
            assert response.status == 200
            assert server.stream_client_count == 3
        finally:
            for response in responses:
                response.close()
            for client in clients:
                client.close()
            server.close()


    def test_preview_limits_frames_without_changing_source_jpegs(self):
        streams = view_camera.CameraStreams('/test/image')
        server = view_camera.CameraWebServer(streams, port=0)
        server.start()
        stopped = threading.Event()
        producer = None
        client = http.client.HTTPConnection(*server.address, timeout=3)
        status_client = http.client.HTTPConnection(*server.address, timeout=3)
        try:
            client.request('GET', '/stream.mjpg?preview_id=first')
            response = client.getresponse()
            assert response.status == 200
            frames = streams.frames(streams.default_topic)
            payloads = {}

            def publish():
                sequence = 0
                while not stopped.is_set():
                    sequence += 1
                    jpeg = b'\xff\xd8\xff' + str(sequence).encode() + b'\xff\xd9'
                    payloads[sequence] = jpeg
                    frames.update(jpeg)
                    stopped.wait(1 / 60)

            producer = threading.Thread(target=publish)
            producer.start()
            received = []
            for _ in range(9):
                assert response.readline() == b'--frame\r\n'
                assert response.readline() == b'Content-Type: image/jpeg\r\n'
                size = int(response.readline().split(b':')[1])
                assert response.readline() == b'\r\n'
                jpeg = response.read(size)
                assert response.read(2) == b'\r\n'
                sequence = int(jpeg[3:-2])
                assert jpeg == payloads[sequence]
                received.append((time.monotonic(), sequence))

            elapsed = received[-1][0] - received[0][0]
            assert elapsed >= 0.75  # Eight intervals at a maximum of 10 Hz.
            assert received[-1][1] - received[0][1] >= 24  # Skip, never queue source frames.
            status_client.request('GET', '/status.json?preview_id=first')
            status = json.load(status_client.getresponse())
            assert status['preview_fps_limit'] == 10
            assert 0 < status['preview_fps'] <= 11
            status_client.request('GET', '/status.json?preview_id=another')
            assert json.load(status_client.getresponse())['preview_fps'] == 0
            assert status['fps'] > 20  # Source reception is not throttled.
        finally:
            stopped.set()
            if producer is not None:
                producer.join(timeout=2)
            client.close()
            status_client.close()
            server.close()


    def test_status_failure_and_missing_frames_preserve_video_connection(self):
        node = shutil.which('node')
        if node is None:
            self.skipTest('Node is required to exercise the embedded Viewer JavaScript')
        script = view_camera._INDEX.decode().split('<script>')[1].split('</script>')[0]
        harness = r'''
    const vm = require('node:vm');
    const assert = require('node:assert/strict');
    let connections = 0, fail = false, ready = true, instance = 'first', total = 1, paused = false;
    const actions = [];
    let clock = 100000;
    const elements = {};
    function element(id) {
      return {id, value:'', children:[], _text:'',
        get textContent(){return this._text+this.children.map(c=>c.textContent).join('');},
        set textContent(value){this._text=value;this.children=[];},
        addEventListener(type,callback){this[type]=callback;},setAttribute(){},
        removeAttribute(){}, replaceWith(next){elements[this.id]=next;},
        replaceChildren(){this.children=[];},appendChild(child){this.children.push(child);},
        set src(value){connections++;}};
    }
    elements.camera=element('camera');
    const context = vm.createContext({
      document:{documentElement:{lang:'zh-CN'},getElementById:id=>elements[id]??=element(id),createElement:()=>element('camera')},
      location:{search:process.argv[1]||''}, URLSearchParams,
      Option:function(){}, encodeURIComponent, AbortSignal, crypto:require('node:crypto').webcrypto, Uint32Array, Date:{now:()=>clock},
      setTimeout(){},
      async fetch(url, options){
        if (fail) throw new Error('status request timed out');
        if(options?.method==='POST'){
          actions.push([url,JSON.parse(options.body)]);
          paused=url==='preview/disconnect';
          return {ok:true,json:async()=>({})};
        }
        return {json:async()=>url==='topics.json'
          ? {topics:['/camera'],auto_select:true,default_topic:'/camera'}
          : {ready,instance_id:instance,interval_ms:33,fps:30,preview_fps_limit:10,
             preview_clients_total:total,preview_client_limit:3,viewer_ip:'192.0.2.127',preview_paused:paused,
             preview_clients:[{ip:'192.0.2.127',count:total}]}};
      }
    });
    const source = require('node:fs').readFileSync(0,'utf8');
    vm.runInContext(source.replace(/refresh\(\);\s*$/, ''), context);
    (async()=>{
      await context.refresh();
      assert.equal(connections,1);
      assert.equal(elements.source.title,process.argv[1]?'/camera/wrist':'/camera');
      fail=true; clock+=10000;
      await context.refresh();
      fail=false;
      await context.refresh();
      assert.equal(connections,1,'status timeout must not replace a healthy video stream');
      ready=false; clock+=10000;
      await context.refresh();
      assert.equal(connections,1,'waiting for ROS frames must preserve its subscription');
      ready=true; elements.camera.onerror();
      await context.refresh();
      assert.equal(connections,2,'an actual image error must still reconnect');
      instance='restarted';
      await context.refresh();
      assert.equal(connections,3,'a restarted Viewer must reconnect');
      total=3; elements.camera.onerror(); clock+=10000;
      await context.refresh();
      assert.equal(connections,3,'full capacity must not cause reconnect loops');
      assert.match(elements.notice.textContent,/名额已满/);
      assert.match(elements.viewers.textContent,/3 \/ 3/);
      assert.match(elements.viewers.textContent,/192\.0\.2\.127 \(本机\) × 3/);
      assert.equal(elements.retry.hidden,false);
      total=2; clock+=10000;
      await context.refresh();
      assert.equal(connections,4,'a blocked viewer reconnects when a slot becomes available');
      const disconnect = elements.viewers.children[1].children[1];
      await disconnect.click();
      assert.deepEqual(actions[0],['preview/disconnect',{ip:'192.0.2.127'}]);
      await context.refresh();
      assert.match(elements.notice.textContent,/预览已暂停/);
      assert.equal(elements.retry.textContent,'恢复预览');
      clock+=10000;await context.refresh();
      assert.equal(connections,4,'a disconnected viewer must not reconnect automatically');
      await elements.retry.click();
      assert.deepEqual(actions[1],['preview/resume',{}]);
      assert.equal(connections,5,'manual resume reconnects the viewer');
    })().catch(error=>{console.error(error);process.exitCode=1;});
    '''
        for search in ('', '?topic=%2Fcamera%2Fwrist'):
            subprocess.run([node, '-e', harness, search], input=script, text=True, check=True, timeout=10)

    def test_stalled_video_client_is_released(self):
        limit = patch.object(view_camera, '_STREAM_WRITE_TIMEOUT_S', 0.2)
        limit.start()
        self.addCleanup(limit.stop)
        streams = view_camera.CameraStreams('/test/image')
        server = view_camera.CameraWebServer(streams, port=0)
        server.start()
        client = socket.create_connection(server.address, timeout=2)
        try:
            client.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4096)
            client.sendall(b'GET /stream.mjpg HTTP/1.0\r\n\r\n')
            deadline = time.monotonic() + 2
            while not server.stream_client_count and time.monotonic() < deadline:
                time.sleep(0.01)
            assert server.stream_client_count == 1
            frames = streams.frames(streams.default_topic)
            # Fill the socket without reading any video, as a stalled proxy does.
            frames.update(b'\xff\xd8\xff' + b'x' * (8 * 1024 * 1024) + b'\xff\xd9')
            deadline = time.monotonic() + 2
            while server.stream_client_count and time.monotonic() < deadline:
                time.sleep(0.01)
            assert server.stream_client_count == 0
            assert not streams.active()
        finally:
            client.close()
            server.close()


    def test_disconnect_device_releases_all_its_topics_and_requires_manual_resume(self):
        streams = view_camera.CameraStreams('/test/image')
        streams.discover(['/camera/other'])
        server = view_camera.CameraWebServer(streams, port=0)
        server.start()
        clients, responses = [], []
        control = http.client.HTTPConnection(*server.address, timeout=3)

        def post(path, body, ip='192.0.2.100'):
            control.request('POST', path, body=json.dumps(body), headers={
                'Content-Type': 'application/json', 'X-Sim2Real-Viewer-IP': ip})
            response = control.getresponse()
            status, data = response.status, response.read()
            return status, json.loads(data) if status == 200 else data

        def open_stream(ip, topic=None):
            client = http.client.HTTPConnection(*server.address, timeout=3)
            clients.append(client)
            path = '/stream.mjpg' + ('?topic=' + topic if topic else '')
            client.request('GET', path, headers={'X-Sim2Real-Viewer-IP': ip})
            response = client.getresponse()
            responses.append(response)
            return response

        try:
            first = open_stream('192.0.2.127')
            second = open_stream('192.0.2.127', '/camera/other')
            other = open_stream('192.0.2.76')
            self.assertEqual([first.status, second.status, other.status], [200, 200, 200])
            self.assertEqual(post('/preview/disconnect', {'ip': 'invalid'})[0], 400)
            self.assertEqual(server.stream_client_count, 3)
            self.assertEqual(post('/preview/disconnect', {'ip': '192.0.2.127'}),
                             (200, {'disconnected': 2}))
            self.assertEqual(first.read(), b'')
            self.assertEqual(second.read(), b'')
            deadline = time.monotonic() + 2
            while server.stream_client_count != 1 and time.monotonic() < deadline:
                time.sleep(.01)
            self.assertEqual(server.stream_client_count, 1)
            self.assertEqual(streams.viewers()['preview_clients'],
                             [{'ip': '192.0.2.76', 'count': 1}])
            self.assertNotIn('/camera/other', streams.active())
            # The remaining machine still receives its original JPEG.
            jpeg = b'\xff\xd8\xffhealthy\xff\xd9'
            streams.frames(streams.default_topic).update(jpeg)
            self.assertEqual(other.readline(), b'--frame\r\n')
            other.readline()
            size = int(other.readline().split(b':')[1])
            other.readline()
            self.assertEqual(other.read(size), jpeg)
            other.read(2)
            self.assertEqual(open_stream('192.0.2.127').status, 403)
            control.request('GET', '/status.json', headers={'X-Sim2Real-Viewer-IP': '192.0.2.127'})
            self.assertTrue(json.load(control.getresponse())['preview_paused'])
            # Another machine cannot resume this device by naming its IP.
            self.assertEqual(post('/preview/resume', {'ip': '192.0.2.127'}, '192.0.2.76')[0], 200)
            self.assertEqual(open_stream('192.0.2.127').status, 403)
            self.assertEqual(post('/preview/resume', {}, '192.0.2.127'), (200, {'resumed': True}))
            self.assertEqual(open_stream('192.0.2.127').status, 200)
        finally:
            for response in responses:
                response.close()
            for client in clients:
                client.close()
            control.close()
            server.close()
