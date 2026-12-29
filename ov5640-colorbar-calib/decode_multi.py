import base64, binascii, re, sys
from PIL import Image
log=open(sys.argv[1],'rb').read().decode('ascii','ignore')
names=sys.argv[2].split(',')
blocks=re.findall(r"FBDUMP_BEGIN\s*\n([A-Za-z0-9+/=\s]+?)\nFBDUMP_END crc32=0x([0-9a-fA-F]{8})",log)
print('blocks',len(blocks))
for (b64,crc),name in zip(blocks,names):
    raw=base64.b64decode(re.sub(r'\s+','',b64))
    ok=(binascii.crc32(raw)&0xffffffff)==int(crc,16)
    print(name,len(raw),'crc_ok',ok)
    assert len(raw)==640*480*2 and ok
    img=Image.new('RGB',(640,480)); px=[]
    for i in range(0,len(raw),2):
        v=raw[i]|(raw[i+1]<<8)
        px.append((((v>>11)&31)*255//31,((v>>5)&63)*255//63,(v&31)*255//31))
    img.putdata(px); img.save(name)
    n=len(px); print(name,'mean',tuple(sum(c[i] for c in px)//n for i in range(3)))
