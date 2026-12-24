import unittest
from analyze import summarize, trial


class Bench(unittest.TestCase):
    def setUp(self):
        self.rows=[f"B1,{100*i},{i},DISARMED,0,1,{-40*i},0,{20*i},{20*i},0,0,0,0,0,0".split(",")
                   for i in range(3)]

    def test_reverse_encoder(self):
        s=summarize(self.rows,"L",2,-40,0.25)["L"]
        self.assertEqual((s["forward_sign"],s["cpr"],s["rpm"],s["m_s"]),(-1,40,600,2.5))

    def test_bad_frames(self):
        for col,value in [(7,"1"),(2,"7"),(1,"900"),(3,"FAULT"),(8,"0")]:
            self.setUp()
            self.rows[-1][col]=value
            with self.assertRaises(ValueError):
                summarize(self.rows,"L",2)

    def test_invalid_range(self):
        self.rows.extend([["T","0","4","NA"],["T","60","0","103"]])
        s=summarize(self.rows,None,target=100)["tof"]
        self.assertEqual((s["valid_fraction"],s["mae_mm"]),(0.5,3))

    def test_motor_direction(self):
        self.rows.append("P,50,150,D1,12,DONE,-4,0,0,0".split(","))
        p=summarize(self.rows,"L",scale=-40)["pulses"][0]
        self.assertEqual((p["L"]["observed_direction"],p["L"]["rpm"]),("forward",60))

    def test_reset(self):
        with self.assertRaises(ValueError):
            trial(['[1,"note","start"]','[2,"rx","BOOT,B1,LOCKED"]','[3,"note","end"]'])
