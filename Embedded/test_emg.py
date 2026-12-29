import unittest,tempfile
from pathlib import Path
import numpy as np
from emg_core import Processor,fit,LABELS
from cyton_settings import configure

class Board:
    def __init__(self):self.r={**{f'CH{i}SET':0x68 for i in range(1,9)},'MISC1':0,'BIAS_SENSP':255,'BIAS_SENSN':255}
    def config_board(self,c):
        if c=='?':return '\n'.join(f'{k}, 00, {v:02X}, 0' for k,v in self.r.items())
        if len(c)>9:
            for j in range(0,len(c),9):self.config_board(c[j:j+9])
            return 'Success'
        i,p,g,t,b,s,s1=map(int,c[1:-1]);self.r[f'CH{i}SET']=(p<<7)|(g<<4)|(s<<3)|t
        for n in ['BIAS_SENSP','BIAS_SENSN']:self.r[n]=(self.r[n]|(1<<(i-1))) if b else (self.r[n]&~(1<<(i-1)))
        return 'Success'

class Tests(unittest.TestCase):
    def test_settings_preserve_gain_and_verify(self):
        b=Board();b.r['CH1SET']=0x19
        with tempfile.TemporaryDirectory() as d:configure(b,Path(d))
        self.assertEqual(b.r['CH1SET'],0x10)
        self.assertEqual(b.r['CH4SET'],0x60);self.assertEqual(b.r['CH8SET'],0xe0);self.assertEqual(b.r['BIAS_SENSP'],0)
    def test_readback_failure(self):
        b=Board();original=b.config_board
        b.config_board=lambda c:original(c) if c=='?' else 'Ignored'
        with tempfile.TemporaryDirectory() as d:self.assertRaises(RuntimeError,configure,b,Path(d))
    def test_chunk_independent_filter(self):
        x=np.random.default_rng(1).normal(size=(1500,4));a=Processor().feed(x);p=Processor();b=[]
        for i in range(0,len(x),13):b.extend(p.feed(x[i:i+13]))
        np.testing.assert_allclose(a,b,rtol=1e-9,atol=1e-9)
    def test_three_labels_and_incomplete_capture(self):
        self.assertRaises(ValueError,fit,{})
        r=np.random.default_rng(5);m=fit({n:r.normal(i*4,.1,(25,20)) for i,n in enumerate(LABELS)})
        self.assertEqual(m.predict([np.full(20,i*4) for i in range(3)]).tolist(),[0,1,2])
if __name__=='__main__':unittest.main()
