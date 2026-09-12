"""MuJoCo height/roll test stand. This is NOT a free-floating robot balance test.

Preserves source inertias, closed chains, tendons and actuators. Locks base x/y,
pitch/yaw, substitutes wheel cylinders for mesh collision and adds flat ground.
The actual C++ LESO/MPC and VMC drive the original four joint motors.
"""
import argparse
import ctypes
import json
import os
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
from verify_support_model import library


def make_rig(path, pose):
    root = ET.parse(path).getroot()
    root.find('compiler').set('meshdir', str((path.parent/'meshes').resolve()))
    root.remove(root.find('keyframe'))
    ET.SubElement(root, 'option', timestep='0.001', integrator='implicitfast', iterations='100')
    world = root.find('worldbody'); base = world.find("body[@name='base_link']")
    base.remove(base.find('freejoint'))
    ET.SubElement(base, 'joint', name='rig_height', type='slide', axis='0 0 1', limited='false')
    ET.SubElement(base, 'joint', name='rig_roll', type='hinge', axis='1 0 0', limited='false')
    for geom in root.iter('geom'):
        geom.set('contype','0'); geom.set('conaffinity','0')
    for side in ('l','r'):
        body = root.find(f".//body[@name='{side}wlink']")
        ET.SubElement(body,'geom',name=f'{side}_contact',type='cylinder',size='.06 .028',
                      quat='.70710678 .70710678 0 0',friction='.8 .005 .0001',
                      contype='1',conaffinity='1',solref='.005 1')
    ET.SubElement(world,'geom',name='ground',type='plane',size='5 5 .1',friction='.8 .005 .0001')
    model = mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    data = mujoco.MjData(model)
    for name,value in pose['joint_positions'].items(): data.qpos[model.joint(name).qposadr[0]] = value
    data.qpos[model.joint('rig_height').qposadr[0]] = pose['requested_height_m']-.116+.06
    mujoco.mj_forward(model,data)
    return model,data


def run(path, audit, lib, mode):
    pose = next(p for p in audit['poses'] if p['requested_height_m']==.24)
    model,data = make_rig(path,pose)
    ptr = np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
    lib.wbr_rig_create.argtypes=[ctypes.c_int,ptr];lib.wbr_rig_create.restype=ctypes.c_void_p
    lib.wbr_rig_destroy.argtypes=[ctypes.c_void_p];lib.wbr_rig_destroy.restype=None
    lib.wbr_rig_step.argtypes=[ctypes.c_void_p,ptr,ptr,ptr,ptr,ctypes.c_double,ctypes.c_int,ptr]
    lib.wbr_rig_step.restype=None
    handle=lib.wbr_rig_create(mode,np.array(audit['xml_geometry_parameters']))
    names=['ljoint1','ljoint4','lwheel','rjoint1','rjoint4','rwheel']
    qa=[model.joint(n).qposadr[0] for n in names];va=[model.joint(n).dofadr[0] for n in names]
    motors=[model.actuator(n+'_actuator').id for n in names]
    hips=[model.body(n).id for n in ('llink1','rlink1')];wheels=[model.body(n).id for n in ('lwlink','rwlink')]
    contact_geoms=[model.geom(n).id for n in ('l_contact','r_contact')]
    rollq=model.joint('rig_roll').qposadr[0];rollv=model.joint('rig_roll').dofadr[0]
    jp=np.zeros((3,model.nv));jr=np.zeros_like(jp)
    records=[];out=np.zeros(9);max_torque=0.;failures=0;eligible=0
    try:
        for step in range(4000):
            # State is kinematic height used by the real controller, not base COM z.
            h=0.;dh=0.
            for hip,wheel in zip(hips,wheels):
                h += .5*(data.xpos[hip,2]-data.xpos[wheel,2])
                for body,sign in ((hip,1),(wheel,-1)):
                    mujoco.mj_jacBody(model,data,jp,jr,body);dh += .5*sign*(jp[2]@data.qvel)
            state=np.array([h,dh,data.qpos[rollq],data.qvel[rollv]])
            contact=all(any(g in (c.geom1,c.geom2) for c in data.contact) for g in contact_geoms)
            reference=.24 if step<500 else .26
            data.xfrc_applied[model.body('base_link').id,2] = -10 if step>=1500 else 0
            data.xfrc_applied[model.body('base_link').id,3] = .4 if step>=1500 else 0
            lib.wbr_rig_step(handle,np.ascontiguousarray(data.qpos[qa]),np.ascontiguousarray(data.qvel[va]),
                             np.ascontiguousarray(data.actuator_force[motors]),state,reference,int(contact),out)
            assert np.all(np.isfinite(out)), 'nonfinite controller output'
            data.ctrl[motors]=out[:6];max_torque=max(max_torque,float(np.max(np.abs(out[:6]))))
            if contact:
                eligible+=1
                if mode and int(out[6])!=1: failures+=1
            records.append([step*.001,h,data.qpos[rollq],reference,float(out[7]),float(out[8])])
            mujoco.mj_step(model,data)
            assert np.all(np.isfinite(data.qpos)) and .12<h<.4 and abs(state[2])<.3, (mode,step,state)
    finally:
        lib.wbr_rig_destroy(handle)
    tail=np.array(records[-1000:]);all_states=np.array(records)
    return {'mode':['coordinated_PD','MPC','MPC_LESO'][mode],
            'mean_height_error_last_1s_m':float(np.mean(np.abs(tail[:,1]-tail[:,3]))),
            'mean_roll_error_last_1s_rad':float(np.mean(np.abs(tail[:,2]))),
            'height_range_m':[float(all_states[:,1].min()),float(all_states[:,1].max())],
            'max_abs_roll_rad':float(np.max(np.abs(all_states[:,2]))),
            'max_abs_motor_torque_Nm':max_torque,'dual_contact_steps':eligible,
            'unsolved_dual_contact_steps':failures,
            'final_disturbance_estimate':tail[-1,4:].tolist()}


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--mjcf',type=Path,default=Path('../rm26_pnx_wbr_mjcf/mjmodel.xml'))
    p.add_argument('--library',type=Path,default=Path('build/algorithm-tests/libsupport_test_bridge.dll' if os.name=='nt' else 'build/algorithm-tests/libsupport_test_bridge.so'))
    p.add_argument('--audit',type=Path,default=Path('tests/artifacts/support_verification.json'))
    p.add_argument('--output',type=Path,default=Path('tests/artifacts/support_rig.json'))
    args=p.parse_args();audit=json.loads(args.audit.read_text(encoding='utf8'))['mjcf_audit'];lib=library(args.library)
    result={'scope':'Height/roll stand, x/y/pitch/yaw locked; cylinder contacts; hip-angle PD; no main FSM or longitudinal LQR; solver wall deadline disabled',
            'mujoco_version':mujoco.mj_versionString(),'step_s':.001,'duration_s':4,
            'height_step_m':.02,'external_force_N':-10,'external_roll_torque_Nm':.4,
            'results':[run(args.mjcf,audit,lib,mode) for mode in range(3)]}
    baseline,mpc,observed=result['results']
    assert all(r['max_abs_motor_torque_Nm']<=20.001 for r in result['results'])
    assert observed['dual_contact_steps']>3900 and observed['unsolved_dual_contact_steps']<100
    assert observed['mean_height_error_last_1s_m']<mpc['mean_height_error_last_1s_m']*.5
    assert observed['mean_roll_error_last_1s_rad']<mpc['mean_roll_error_last_1s_rad']*.5
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,indent=2)+'\n',encoding='utf8')
    print(json.dumps(result,indent=2))
