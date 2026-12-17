import struct
import unittest
from capture import checksum, packets, events, MAGIC, probe_bytes

def packet(kind,seq,body):
    h=struct.pack("<BBHI",2,kind,len(body),seq)
    return MAGIC+h+struct.pack("<I",checksum(body,checksum(h)))+body

def diag():
    return dict.fromkeys(("valid_packets","invalid_headers","bad_checksums","missing_packets",
                          "restarts_or_duplicates","skipped_bytes","tail_bytes","truncated_candidates","invalid_payloads"),0)

class CaptureTest(unittest.TestCase):
    def test_frames_and_events(self):
        body=(struct.pack("<QH",1000,4)
              +struct.pack("<IIB",1,0x606,4)+bytes.fromhex("40406000")
              +struct.pack("<IIB",150,0x586,8)+bytes.fromhex("4B40600002000000")
              +struct.pack("<IIB",200,0x77f|(2<<29),8)
              +struct.pack("<IIB",300,2,16))
        d=diag()
        [(kind,data)]=list(packets(packet(1,0,body),d))
        self.assertEqual(kind,1)
        self.assertEqual(events(data),[
            ("F",1001,0x606,4,bytes.fromhex("40406000"),0),
            ("F",1150,0x586,8,bytes.fromhex("4B40600002000000"),0),
            ("F",1200,0x77f,8,b"",2),("E",1300,2)])
    def test_corruption_and_gap(self):
        a=packet(2,1,bytes(44))
        b=bytearray(packet(2,2,bytes(44))); b[-1]=1
        c=packet(2,3,bytes(44))
        d=diag()
        self.assertEqual(len(list(packets(b"noise"+a+b+c,d))),2)
        self.assertEqual(d["bad_checksums"],1)
        self.assertEqual(d["missing_packets"],1)
    def test_probe(self):
        def stat(t, baud=921600):
            return struct.pack("<Q11I",t,0,0,1,0,0,0,1,0,0,baud,baud)
        raw=b"".join(packet(2,i,stat(1000000*i)) for i in range(3))
        self.assertTrue(probe_bytes(raw,921600)[0])
        self.assertFalse(probe_bytes(raw,2000000)[0])
        self.assertFalse(probe_bytes(raw[:20],921600)[0])
        corrupt=bytearray(raw); corrupt[40]^=1
        self.assertFalse(probe_bytes(bytes(corrupt),921600)[0])

    def test_bad_payload(self):
        with self.assertRaises(ValueError):
            events(struct.pack("<QH",0,0))

if __name__=="__main__":
    unittest.main()
