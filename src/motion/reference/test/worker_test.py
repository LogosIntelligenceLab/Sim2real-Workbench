import sys
from pathlib import Path
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'python'))
from robot_reference.worker import handle, contract, PROTOCOL
from robot_reference.observation import ObservationCache
from robot_reference.protocol import JOINT_NAMES

class Fake:
    def contract(self):
        return dict(history_frames=3, fps=50., joint_names=list(JOINT_NAMES), representation='xyz_wxyz_q29')
    def infer(self, request, observations):
        future = np.repeat(request['history'][-1:], 5, axis=0)
        future[:, 0] += np.arange(1, 6)*.01
        return future

class WorkerTest(unittest.TestCase):
    def test_contract_and_result_identity(self):
        backend = Fake()
        history = np.zeros((3,36));history[:,3]=1
        request = dict(protocol=PROTOCOL, type='infer', request_id=4, session='test', epoch=2,
                       based_on_sequence=12, cutoff_ns=200, history=history.tolist(), instruction='go')
        reply=handle(backend, request, contract(backend))
        self.assertTrue(reply['ok']);self.assertEqual(reply['epoch'],2)
        self.assertEqual(reply['based_on_sequence'],12);self.assertEqual(len(reply['future']),5)
        request['history'][0][0]=float('nan')
        self.assertFalse(handle(backend,request,contract(backend))['ok'])
    def test_external_joint_layout(self):
        backend = Fake()
        names = [f'axis_{i}' for i in range(256)]
        backend.contract = lambda: dict(history_frames=1, fps=50., joint_names=names, representation='xyz_wxyz_q256')
        request = dict(protocol=PROTOCOL, type='infer', request_id=1, session='robot', epoch=1,
                       based_on_sequence=1, cutoff_ns=1, history=[[0.,0.,0.,1.,0.,0.,0.] + [0.]*256],
                       instruction='hold')
        self.assertEqual(len(handle(backend, request, contract(backend))['future'][0]), 263)
        request['history'][0].pop()
        self.assertFalse(handle(backend, request, contract(backend))['ok'])
        names[-1] = names[0]
        with self.assertRaises(ValueError):
            contract(backend)

    def test_observation_validity_and_alignment(self):
        cache=ObservationCache(2)
        cache.add('camera','old',900,900)
        cache.add('camera','new',1000,1000)
        snap=cache.snapshot(100,1050,1000)['camera']
        self.assertTrue(snap['valid']);self.assertEqual(snap['message'],'new')
        self.assertFalse(cache.snapshot(100,1200,1000)['camera']['valid'])

if __name__=='__main__':unittest.main()
