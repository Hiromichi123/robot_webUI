"""Bounded Point-LIO dense scan adapter with timestamped pose interpolation."""
import collections
import json
from pathlib import Path
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import PointCloud2,PointField,CompressedImage,CameraInfo
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from lidar_recorder.pcd_io import PoseBuffer,decode_cloud
from lidar_recorder.color_projection import visible_projection
import yaml

def ns(msg):
    return msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec


def deskew_world(xyz,offsets,stamp,poses):
    """Interpolate scan-time poses in 2ms groups; no latest-pose substitution."""
    if poses.nearest(stamp) is None or poses.nearest(stamp)[2] > .002:
        return None
    output=np.empty_like(xyz)
    if offsets is None:
        rotation,position,_=poses.interpolate(stamp)
        return xyz @ rotation.T+position
    times=stamp+np.rint((offsets-offsets.max())*1e6).astype(np.int64)
    groups=times//2000000
    for group in np.unique(groups):
        mask=groups==group
        pose=poses.interpolate(int(np.median(times[mask])))
        if pose is None or pose[2] > .12:
            return None
        rotation,position,_=pose
        output[mask]=xyz[mask] @ rotation.T+position
    return output


class DenseWorld(Node):
    def __init__(self, *, voxel_m=.02, image_side=960, process_period=.2, local_only=False, use_camera=True):
        super().__init__('pointlio_dense_world')
        self.voxel_m=voxel_m
        self.image_side=image_side
        cv2.setNumThreads(1)
        self.poses=PoseBuffer(maxlen=300)
        self.pending=None
        self.received_clouds=0
        self.replaced_pending=0
        self.image=None
        self.image_stamp=0
        self.info=None
        self.last_image=0
        self.frames=self.points=self.colored=self.dropped=0
        self.process_ms=0
        # 相机外参只在需要上色(use_camera=True)时才加载；纯几何保存不依赖
        # 已移除的 fastlivo_ws/avia_mid360.yaml。
        if use_camera:
            cfg=yaml.safe_load((Path.home()/'fastlivo_ws/avia_mid360.yaml').read_text())['/**']['ros__parameters']['extrin_calib']
            rcl=np.array(cfg['Rcl']).reshape(3,3)
            pcl=np.array(cfg['Pcl'])
        else:
            rcl=np.eye(3)
            pcl=np.zeros(3)
        mapping=yaml.safe_load((Path.home()/'jxg-web-server/scripts/mid360_mesh.yaml').read_text())['/**']['ros__parameters']['mapping']
        rli=np.array(mapping['extrinsic_R']).reshape(3,3).T
        pli=-rli @ np.array(mapping['extrinsic_T'])
        self.rci=rcl @ rli
        self.pci=rcl @ pli + pcl
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub=None if local_only else self.create_publisher(PointCloud2,'/pointlio/dense_world',2)
        self.status=None if local_only else self.create_publisher(String,'/pointlio/dense_status',2)
        self.create_subscription(PointCloud2,'/cloud_registered_body',self.cloud,qos)
        self.create_subscription(Odometry,'/aft_mapped_to_init',self.pose,qos)
        if use_camera:
            self.create_subscription(CompressedImage,'/camera/image_stamped/compressed',self.receive_image,qos)
            self.create_subscription(CameraInfo,'/camera/color_info_stamped',self.camera_info,qos)
        self.create_timer(process_period,self.process)
        self.create_timer(2,self.publish_status)

    def cloud(self,msg):
        self.received_clouds+=1
        if self.pending is not None:self.replaced_pending+=1
        self.pending=msg

    def pose(self,msg):
        p,q=msg.pose.pose.position,msg.pose.pose.orientation
        if np.isfinite([p.x,p.y,p.z,q.x,q.y,q.z,q.w]).all():
            self.poses.add(ns(msg),[q.x,q.y,q.z,q.w],[p.x,p.y,p.z])

    def camera_info(self,msg):
        if msg.k[0]>0 and msg.k[4]>0:
            self.info=(np.array([msg.k[0],msg.k[4],msg.k[2],msg.k[5]]),msg.width,msg.height)

    def receive_image(self,msg):
        now=time.monotonic()
        if now-self.last_image < .22 or len(msg.data)>4*1024*1024:
            return
        self.last_image=now
        image=cv2.imdecode(np.frombuffer(bytes(msg.data),np.uint8),cv2.IMREAD_COLOR)
        if image is None:
            return
        h,w=image.shape[:2]
        if h*w>8000000:
            return
        scale=min(1,self.image_side/max(h,w)) if self.image_side>0 else 1
        self.image=cv2.resize(image,(round(w*scale),round(h*scale)),interpolation=cv2.INTER_AREA)
        self.image_stamp=ns(msg)

    def process(self):
        if self.pending is None:
            return
        start=time.monotonic()
        msg=self.pending
        if msg.width*msg.height>200000 or msg.height!=1 or msg.is_bigendian or msg.header.frame_id!='body':
            self.pending=None;self.dropped+=1;return
        stamp=ns(msg)
        # Allow odometry arriving after the cloud to catch up on the next tick.
        nearest=self.poses.nearest(stamp)
        if nearest is None or nearest[2]>.002:
            if self.poses.nearest(stamp) and self.poses.nearest(stamp)[2]>.5:
                self.pending=None;self.dropped+=1
            return
        self.pending=None
        xyz=np.column_stack([np.ndarray((msg.width,),dtype='<f4',buffer=bytes(msg.data),
                         offset=next(f.offset for f in msg.fields if f.name==name),strides=(msg.point_step,))
                         for name in ('x','y','z')])
        intensity_field=next((f for f in msg.fields if f.name=='intensity' and f.datatype==7),None)
        intensity=np.ndarray((msg.width,),dtype='<f4',buffer=bytes(msg.data),offset=intensity_field.offset,
                             strides=(msg.point_step,)).copy() if intensity_field else np.zeros(msg.width)
        curvature=next((f for f in msg.fields if f.name=='curvature'),None)
        offsets=np.ndarray((msg.width,),dtype='<f4',buffer=bytes(msg.data),offset=curvature.offset,
                           strides=(msg.point_step,)).copy() if curvature else None
        maximum=offsets.max() if offsets is not None else None
        valid=np.isfinite(xyz).all(axis=1)&(np.linalg.norm(xyz,axis=1)<=10)
        if offsets is not None:
            valid &= np.isfinite(offsets)
            if not np.isfinite(maximum) or maximum>200 or maximum<0:
                self.dropped+=1;return
            # Preserve full scan end when range filtering removed the last point.
            offsets=offsets[valid]-maximum
        xyz=xyz[valid]
        if not len(xyz):
            return
        # Keep reference end=0 even if the filtered scan ends earlier.
        if offsets is not None:
            padded_xyz=np.vstack((xyz,np.zeros((1,3))))
            output=deskew_world(padded_xyz,np.append(offsets,0),stamp,self.poses)
            world=output[:-1] if output is not None else None
        else:world=deskew_world(xyz,None,stamp,self.poses)
        if world is None:
            self.dropped+=1;return
        intensity=intensity[valid]
        if self.voxel_m>0:
            _,indices=np.unique(np.floor(world/self.voxel_m).astype(np.int64),axis=0,return_index=True)
            indices=np.sort(indices);world=world[indices];intensity=intensity[indices]
        arr=np.zeros((len(world),5),np.float32);arr[:,:3]=world;arr[:,3]=np.nan_to_num(intensity);arr[:,4]=np.nan
        colored=0
        if self.image is not None and self.info is not None and abs(self.image_stamp-stamp)<250000000:
            pose=self.poses.interpolate(self.image_stamp)
            if pose is not None and pose[2]<.12:
                rotation,position,_=pose
                camera_rotation=self.rci @ rotation.T
                translation=self.pci-camera_rotation @ position
                k,iw,ih=self.info;h,w=self.image.shape[:2]
                if iw>0 and ih>0:
                    k=k*np.array([w/iw,h/ih,w/iw,h/ih])
                    ids,u,v,_=visible_projection(world,camera_rotation,translation,k,self.image.shape)
                    bgr=self.image[v,u].astype(np.uint32)
                    arr[ids,4]=((bgr[:,2]<<16)|(bgr[:,1]<<8)|bgr[:,0]).view(np.float32)
                    colored=len(ids)
        out=PointCloud2();out.header=msg.header;out.header.frame_id='camera_init'
        out.height=1;out.width=len(arr);out.point_step=20;out.row_step=len(arr)*20
        out.fields=[PointField(name=name,offset=i*4,datatype=7,count=1)
                    for i,name in enumerate(('x','y','z','intensity','rgb'))]
        out.is_dense=False;out.data=arr.tobytes()
        self.pub.publish(out)
        self.frames+=1;self.points+=len(arr);self.colored+=colored
        self.process_ms=round((time.monotonic()-start)*1000,1)

    def publish_status(self):
        msg=String();msg.data=json.dumps({'frames':self.frames,'points':self.points,'colored':self.colored,
            'dropped':self.dropped,'processing_ms':self.process_ms,'pose_buffer':len(self.poses),
            'max_range_m':10,'voxel_m':self.voxel_m,'backend':'pointlio'})
        if self.status is not None:self.status.publish(msg)


def main():
    rclpy.init();node=DenseWorld()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
