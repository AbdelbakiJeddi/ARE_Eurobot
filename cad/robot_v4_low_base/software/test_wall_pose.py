"""Draws walls at known places through a simulated wide camera, adds blur and noise, and compares."""
import numpy as np, cv2, wall_pose as w
W,H=2304,1296
f=W/2/np.tan(np.radians(51)); K=np.array([[f,0,W/2],[0,f,H/2],[0,0,1.]])
rng=np.random.default_rng(1); tag=cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),13,480)
def view(x,y,yaw,noise=6,blur=1.2,rows=(0,1,2)):
    # each stone may be upside down
    img=np.full((H,W),95,np.uint8); R=w.cam_to_robot(); c,s=np.cos(np.radians(yaw)),np.sin(np.radians(yaw))
    def pr(P): q=(np.array(P)-w.LENS)@R; return np.c_[f*q[:,0]/q[:,2]+W/2,f*q[:,1]/q[:,2]+H/2]
    for r in rows:
        jx,jy=rng.normal(0,.6,2) if len(rows)>1 else (0,0)   # stones are not stacked perfectly
        pt=lambda a,z:[x+jx-s*a,y+jy+c*a,z]
        face=np.array([pt(160,110*r+110),pt(-160,110*r+110),pt(-160,110*r),pt(160,110*r)])
        cv2.fillConvexPoly(img,np.round(pr(face)*16).astype(np.int32),170,cv2.LINE_AA,4)
        turned=np.rot90(tag,2*rng.integers(2)).copy()
        for h,src in ((50,np.full((600,600),255,np.uint8)),(40,turned)):
            d=pr([pt(h,55+110*r+h),pt(-h,55+110*r+h),pt(-h,55+110*r-h),pt(h,55+110*r-h)]).astype(np.float32); n=src.shape[0]
            M=cv2.getPerspectiveTransform(np.float32([[0,0],[n,0],[n,n],[0,n]]),d)
            big=cv2.warpPerspective(src,M,(W,H),flags=cv2.INTER_AREA); m=cv2.warpPerspective(np.full_like(src,255),M,(W,H)); img=np.where(m>127,big,img)
    img=cv2.GaussianBlur(img,(0,0),blur); return np.clip(img.astype(np.int16)+rng.normal(0,noise,img.shape).astype(np.int16),0,255).astype(np.uint8)
E=[];miss=0
for k in range(40):
    x=w.LENS[0]+rng.uniform(210,250); y=rng.uniform(-30,30); yaw=rng.uniform(-10,10)
    im=view(x,y,yaw); r=w.wall_pose(im,K)
    if r['stones']<3: miss+=1; continue
    E.append((r['x']-x,r['y']-y,r['yaw']-yaw))
    if k==0: cv2.imwrite('view.png',im)
E=np.abs(np.array(E)); print('pictures 40, not all 3 tags',miss,'| worst error x %.1f mm, y %.1f mm, yaw %.2f deg | typical %.1f, %.1f, %.2f'%(*E.max(0),*np.median(E,0)))
print(w.wall_pose(view(330,0,0.3),K)); print(w.wall_pose(view(330,12,-6),K)); print(w.wall_pose(np.full((H,W),120,np.uint8),K))
