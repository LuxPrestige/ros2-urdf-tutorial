"""Evaluate URDF transforms and compare with independent textbook equations."""
from pathlib import Path
import math
import xml.etree.ElementTree as ET
import numpy as np

DIRECTORY = Path(__file__).resolve().parent


def rotation(axis, angle):
    axis = np.asarray(axis, dtype=float)
    axis /= np.linalg.norm(axis)
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def homogeneous(r, p):
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = r, p
    return t


def origin(element):
    o = element.find('origin')
    p = np.fromstring(o.get('xyz', '0 0 0'), sep=' ')
    roll, pitch, yaw = np.fromstring(o.get('rpy', '0 0 0'), sep=' ')
    r = rotation([0, 0, 1], yaw) @ rotation([0, 1, 0], pitch) @ rotation([1, 0, 0], roll)
    return homogeneous(r, p)


def transforms(model, values):
    robot = ET.parse(DIRECTORY / f'{model}.urdf').getroot()
    frames = {'base_link': np.eye(4)}
    for j in robot.findall('joint'):
        parent, child = j.find('parent').get('link'), j.find('child').get('link')
        kind = j.get('type')
        motion = np.eye(4)
        if kind != 'fixed':
            axis = np.fromstring(j.find('axis').get('xyz'), sep=' ')
            q = values[j.get('name')]
            limit = j.find('limit')
            if not float(limit.get('lower')) - 1e-10 <= q <= float(limit.get('upper')) + 1e-10:
                raise ValueError(f'{model} {j.get("name")}: outside teaching limits')
            if kind == 'revolute':
                motion[:3, :3] = rotation(axis, q)
            elif kind == 'prismatic':
                motion[:3, 3] = axis * q
        frames[child] = frames[parent] @ origin(j) @ motion
    return robot, frames


def planar_ik(x, y, l1, l2):
    c = (x*x + y*y - l1*l1 - l2*l2)/(2*l1*l2)
    if abs(c) > 1 + 1e-12:
        raise ValueError('unreachable target')
    c = max(-1., min(1., c))  # Floating-point tolerance only.
    return [(math.atan2(y, x) - math.atan2(l2*math.sin(b), l1+l2*math.cos(b)), b)
            for b in (math.acos(c), -math.acos(c))]


def examples():
    rad = math.radians
    p1 = planar_ik(1.2, .9, 1., .8)
    phi = rad(60)
    p2 = [(a,b,phi-a-b) for a,b in planar_ik(1.3-.3*math.cos(phi),.9-.3*math.sin(phi),1.,.8)]
    r,z=math.hypot(.3,.3),.9-.5
    p4=(math.atan2(.3,.3),math.atan2(r,z),math.hypot(r,z))
    p5=[(a,b,.15,a+b-rad(45)) for a,b in planar_ik(.3,.35,.35,.25)]
    p6=[(math.atan2(.2,.3),a,b) for a,b in planar_ik(math.hypot(.3,.2),.2,.35,.3)][::-1]
    return {
      'problem1': {'fk': (rad(30),rad(45)), 'ik_a':p1[0], 'ik_b':p1[1]},
      'problem2': {'fk': (rad(20),rad(40),rad(-30)), 'ik_a':p2[0], 'ik_b':p2[1]},
      'problem3': {'fk': (rad(30),.5,.4), 'ik_a':(math.atan2(.3,.4),.6,.5)},
      'problem4': {'fk': (rad(45),rad(30),.6), 'ik_a':p4, 'ik_b':(p4[0]-math.pi,-p4[1],p4[2])},
      'problem5': {'fk': (rad(30),rad(60),.15,rad(20)), 'ik_a':p5[0], 'ik_b':p5[1]},
      'problem6': {'fk': (rad(30),rad(45),rad(-60)), 'ik_a':p6[0], 'ik_b':p6[1], 'ik_c':(p6[0][0]-math.pi, math.pi-p6[0][1], -p6[0][2]), 'ik_d':(p6[1][0]-math.pi, -math.pi-p6[1][1], -p6[1][2])},
    }

ENDS={'problem1':'link3','problem2':'link4','problem3':'link3','problem4':'link3','problem5':'link4','problem6':'link4'}
PRISMATIC={'problem3':(1,2),'problem4':(2,), 'problem5':(2,)}
TARGETS={'problem1':[1.2,.9,0],'problem2':[1.3,.9,0],'problem3':[-.3,.4,.6],'problem4':[.3,.3,.9],'problem5':[.3,.35,.25],'problem6':[.3,.2,.6]}

def joint_values(model, pose):
    return {f'joint{i}': q for i,q in enumerate(examples()[model][pose],1)}


def analytical(model,q):
    a,b,*rest=q
    if model in ('problem1','problem2'):
        x=math.cos(a)+.8*math.cos(a+b); y=math.sin(a)+.8*math.sin(a+b)
        if rest: x+=.3*math.cos(a+b+rest[0]); y+=.3*math.sin(a+b+rest[0])
        return np.array([x,y,0])
    c=rest[0]
    if model=='problem3': return np.array([-c*math.sin(a),c*math.cos(a),b])
    if model=='problem4': return np.array([c*math.sin(b)*math.cos(a),c*math.sin(b)*math.sin(a),.5+c*math.cos(b)])
    if model=='problem5': return np.array([.35*math.cos(a)+.25*math.cos(a+b),.35*math.sin(a)+.25*math.sin(a+b),.4-c])
    r=.35*math.cos(b)+.3*math.cos(b+c)
    return np.array([r*math.cos(a),r*math.sin(a),.4+.35*math.sin(b)+.3*math.sin(b+c)])


def mdh_rows(model,q):
    a,b,*rest=q
    if model=='problem1': return [(0,0,0,a),(0,1.,0,b),(0,.8,0,0)]
    if model=='problem2': return [(0,0,0,a),(0,1.,0,b),(0,.8,0,rest[0]),(0,.3,0,0)]
    c=rest[0]; p=math.pi
    if model=='problem3': return [(0,0,0,a),(0,0,b,0),(-p/2,0,c,0)]
    if model=='problem4': return [(0,0,.5,a),(-p/2,0,0,b),(p/2,0,c,0)]
    if model=='problem5': return [(0,0,.4,a),(0,.35,0,b),(p,.25,c,0),(0,0,0,rest[1])]
    return [(0,0,.4,a),(p/2,0,0,b),(0,.35,0,c),(0,.3,0,0)]


def mdh_matrix(alpha,a,d,theta):
    c,s=math.cos(theta),math.sin(theta); ca,sa=math.cos(alpha),math.sin(alpha)
    return np.array([[c,-s,0,a],[s*ca,c*ca,-sa,-d*sa],[s*sa,c*sa,ca,d*ca],[0,0,0,1]])


def main():
    import argparse
    parser=argparse.ArgumentParser(); parser.add_argument('model',nargs='?',choices=list(ENDS)); args=parser.parse_args()
    count=0
    for model,poses in examples().items():
        if args.model and args.model!=model: continue
        for pose,q in poses.items():
            robot,frames=transforms(model,joint_values(model,pose))
            t=np.eye(4)
            for i,row in enumerate(mdh_rows(model,q),1):
                t=t@mdh_matrix(*row)
                np.testing.assert_allclose(frames[f'link{i}'],t,atol=1e-9,rtol=0)
            end=frames[ENDS[model]]
            np.testing.assert_allclose(end[:3,3],analytical(model,q),atol=1e-9,rtol=0)
            if pose!='fk': np.testing.assert_allclose(end[:3,3],TARGETS[model],atol=1e-9,rtol=0)
            if model in ('problem1','problem2','problem5'):
                yaw=math.atan2(end[1,0],end[0,0]); expected=sum(q) if model!='problem5' else q[0]+q[1]-q[3]
                assert abs(math.atan2(math.sin(yaw-expected),math.cos(yaw-expected)))<1e-9
                if pose!='fk' and model in ('problem2','problem5'): assert abs(yaw-math.radians(60 if model=='problem2' else 45))<1e-9
            display=[round(v if i in PRISMATIC.get(model,()) else math.degrees(v),6) for i,v in enumerate(q)]
            print(f'{model} {pose:4} q(deg,m)={display} xyz(m)={np.round(end[:3,3],6)}'); count+=1
    print(f'PASS: {count} poses; all link transforms, positions and target checks agree.')

if __name__=='__main__': main()
