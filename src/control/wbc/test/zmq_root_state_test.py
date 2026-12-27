"""Exercise native state decoding across v1, v2 and v3 using real local ZMQ packets."""
import socket
import struct
import subprocess
import sys
import time

import numpy as np
import zmq


def wide_layout(binary, context):
    count = 256
    with context.socket(zmq.PUB) as publisher, context.socket(zmq.SUB) as subscriber:
        state_port = publisher.bind_to_random_port('tcp://127.0.0.1')
        with socket.socket() as probe:
            probe.bind(('127.0.0.1', 0))
            command_port = probe.getsockname()[1]
        subscriber.setsockopt(zmq.SUBSCRIBE, b'')
        subscriber.connect(f'tcp://127.0.0.1:{command_port}')
        values = np.r_[1, 0, 0, 0, 0, 0, 0, np.arange(count), -np.arange(count),
                       np.zeros(count), 0, 0, 0, 1, 2, 3].astype('<f4')
        packet = struct.pack('<III', count, 42, 3) + values.tobytes()
        process = subprocess.Popen([binary, str(state_port), str(command_port), '--wide'],
                                   stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            deadline = time.monotonic() + 6
            received = False
            while process.poll() is None and time.monotonic() < deadline:
                publisher.send(packet)
                if not subscriber.poll(10):
                    continue
                command = subscriber.recv()
                assert len(command) == 4 + 5 * count * 4 + 16 and len(command) > 4096
                assert struct.unpack_from('<I', command)[0] == count
                arrays = np.frombuffer(command, '<f4', count=5 * count, offset=4).reshape(5, count)
                np.testing.assert_array_equal(arrays[0], np.arange(count))
                assert np.all(arrays[1:4] == 0) and np.all(arrays[4] == 2)
                received = True
            _, error = process.communicate(timeout=1)
            assert process.returncode == 0 and received, error
        finally:
            if process.poll() is None:
                process.kill()
                process.wait()


def main(binary):
    context=zmq.Context()
    try:
        wide_layout(binary, context)
        for version in (1,2,3):
            publisher=context.socket(zmq.PUB)
            state_port=publisher.bind_to_random_port('tcp://127.0.0.1')
            with socket.socket() as probe:
                probe.bind(('127.0.0.1',0));command_port=probe.getsockname()[1]
            values=np.r_[1.,0.,0.,0.,.1,.2,.3,np.arange(87)*.01].astype('<f4')
            extra=[]
            if version>=2:extra.extend([.25,-.4,.81])
            if version==3:extra.extend([.7,-.2,.11])
            packet=struct.pack('<III',29,42,version)+values.tobytes()+np.array(extra,dtype='<f4').tobytes()
            process=subprocess.Popen([binary,str(state_port),str(command_port),'--inspect'],stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
            try:
                deadline=time.monotonic()+6
                while process.poll() is None and time.monotonic()<deadline:
                    publisher.send(packet);time.sleep(.01)
                output,error=process.communicate(timeout=1)
                assert process.returncode==0,error
                got=np.fromstring(output,sep=' ')
                expected=[42,int(version>=2),int(version==3),*extra]
                np.testing.assert_allclose(got,expected,atol=1e-6)
            finally:
                if process.poll() is None:process.kill();process.wait()
                publisher.close(0)
    finally:context.term()
    print('Native ZMQ v1 absent / v2 position / v3 position+velocity passed')


if __name__=='__main__':main(sys.argv[1])
