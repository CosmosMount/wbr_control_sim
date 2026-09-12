"""Independent SciPy QP check and compiled MuJoCo closed-chain geometry audit."""
import argparse
import ctypes
import hashlib
import json
import os
import shutil
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares, minimize, LinearConstraint


def library(path):
    if os.name == 'nt' and shutil.which('g++'):
        with os.add_dll_directory(str(Path(shutil.which('g++')).parent)):
            lib = ctypes.CDLL(str(path.resolve()))
    else:
        lib = ctypes.CDLL(str(path.resolve()))
    ptr = np.ctypeslib.ndpointer(dtype=np.float64, flags='C_CONTIGUOUS')
    lib.wbr_support_solve.argtypes = [ptr, ctypes.c_double, ptr, ptr, ptr, ptr]
    lib.wbr_support_solve.restype = ctypes.c_int
    lib.wbr_geometry.argtypes = [ptr, ptr]
    lib.wbr_geometry_parameters.argtypes = [ptr,ptr,ptr]
    return lib


def qp_check(lib):
    mass, inertia, b, g, dt, n = 15.5189162, .50854391, .22455, 9.81, .01, 15
    eq = mass*g/2
    A = np.eye(4); A[0,1] = A[2,3] = dt
    B = np.array([[dt*dt/(2*mass)]*2, [dt/mass]*2,
                  [dt*dt*b/(2*inertia), -dt*dt*b/(2*inertia)], [dt*b/inertia, -dt*b/inertia]])*eq
    S = np.zeros((4*n,2*n)); power = np.eye(4)
    for k in range(n):
        for j in range(k+1): S[4*k:4*k+4,2*j:2*j+2] = np.linalg.matrix_power(A,k-j)@B
    D = np.eye(2*n)
    for i in range(2,2*n): D[i,i-2] = -1
    Q = np.tile([1600,16,400,4],n); Q[-4:] *= 5
    H = 2*(S.T@(Q[:,None]*S)+.05*np.eye(2*n)+.1*D.T@D)
    records = []
    for x, reference, dist in [([.24,0,0,0],.28,[0,0]), ([.25,.04,.04,-.08],.24,[.8,1]), ([.18,-.03,-.05,.1],.22,[-.5,-.5])]:
        x = np.array(x,dtype=np.float64); dist = np.array(dist,dtype=np.float64)
        previous = np.array([eq,eq]); bounds = np.array([0.,0.,150.,130.]); out = np.zeros(6)
        status = lib.wbr_support_solve(x,reference,dist,previous,bounds,out)
        free=[]; state=x.copy()
        affine=np.array([.5*dt*dt*(dist[0]-g),dt*(dist[0]-g),.5*dt*dt*dist[1],dt*dist[1]])
        for k in range(n): state=A@state+affine; free.extend(state)
        free=np.array(free); ref=np.tile([reference,0,0,0],n); prev=np.zeros(2*n);prev[:2]=previous/eq
        linear=2*S.T@(Q*(free-ref))-.1*np.ones(2*n)-.2*D.T@prev
        pick=np.array([4*k+j for k in range(n) for j in (0,2)])
        C=np.vstack([np.eye(2*n),D,S[pick]])
        lower=np.r_[np.tile(bounds[:2]/eq,n),prev-1500*dt/eq,np.tile([.16,-.3],n)-free[pick]]
        upper=np.r_[np.tile(bounds[2:]/eq,n),prev+1500*dt/eq,np.tile([.36,.3],n)-free[pick]]
        opt=minimize(lambda u:.5*u@H@u+linear@u,np.ones(2*n),jac=lambda u:H@u+linear,
                     method='SLSQP',constraints=LinearConstraint(C,lower,upper),
                     options={'ftol':1e-10,'maxiter':1000})
        error=float(np.max(np.abs(out[:2]-opt.x[:2]*eq)))
        assert status == 1 and opt.success and error < .08, (status,opt.message,error)
        records.append({'state':x.tolist(),'cpp_force':out[:2].tolist(),'scipy_force':(opt.x[:2]*eq).tolist(),
                        'max_first_force_difference_N':error,'cpp_iterations':out[4]})
    return records


def mjcf_audit(path, lib):
    import mujoco
    model=mujoco.MjModel.from_xml_path(str(path.resolve())); data=mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model,data,model.key('home').id)
    data.qpos[:3]=0
    names=['ljoint1','ljoint4','lwheel','rjoint1','rjoint4','rwheel']
    active=[model.joint(name).qposadr[0] for name in names]
    loop_pairs=[('llink4_site1','llink1_site1'),('llink4_site2','llink1_site2'),
                ('rlink4_site1','rlink1_site1'),('rlink4_site2','rlink1_site2')]
    sid=[(model.site(a).id,model.site(b).id) for a,b in loop_pairs]
    hips=[model.body(name).id for name in ['llink1','rlink1']]
    wheels=[model.body(name).id for name in ['lwlink','rwlink']]
    movable=[j for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE and model.jnt_qposadr[j] not in [active[2],active[5]]]
    addresses=[model.jnt_qposadr[j] for j in movable]
    lower=np.array([model.jnt_range[j,0] if model.jnt_limited[j] else -3.1 for j in movable])
    upper=np.array([model.jnt_range[j,1] if model.jnt_limited[j] else 3.1 for j in movable])
    def loops(): return np.concatenate([data.site_xpos[a]-data.site_xpos[b] for a,b in sid])
    mujoco.mj_forward(model,data)
    home_residual=float(np.max(np.abs(loops())))
    records=[]
    # Link direction constants follow the actual XML body translations in x/z.
    first=model.body('llink1_child1').pos[[0,2]]
    second=model.body('lwlink').pos[[0,2]]
    front=model.body('llink4_child1').pos[[0,2]]
    off1=-np.arctan2(-first[1],-first[0]); off4=-np.arctan2(front[1],front[0])
    def in_link_frame(site, angle):
        v=model.site(site).pos[[0,2]]*np.array([1,-1])
        c,s=np.cos(angle),np.sin(angle)
        return np.array([[c,s],[-s,c]])@v
    p1=in_link_frame('lspringsite1',np.pi+off1)
    p2=in_link_frame('lspringsite2',np.arctan2(-second[1],second[0]))
    span=abs(model.body('llink1_child1').pos[1]+model.site('lspringsite2').pos[1]-model.site('lspringsite1').pos[1])
    calibrated=np.r_[np.linalg.norm(first),np.linalg.norm(second),off1,off4,-off1,-off4,p1,p2,span]
    # A numerical initial guess for the same source model, not a replacement MJCF.
    seed=np.array([.312,-.533,-.568,.533,-.186,.533,-.312,.533,.568,-.533,.186,-.533])
    for height,alpha in [(.18,0),(.24,0),(.30,0),(.21,.12),(.27,-.12)]:
        def residual(q):
            data.qpos[addresses]=q; mujoco.mj_forward(model,data)
            position=[]
            for hip,wheel in zip(hips,wheels):
                d=data.xpos[wheel]-data.xpos[hip]
                position.extend([d[0]+height*np.tan(alpha),d[2]+height])
            return np.r_[loops(),position]
        opt=least_squares(residual,np.clip(seed,lower+1e-6,upper-1e-6),bounds=(lower,upper),
                          xtol=1e-12,ftol=1e-12,gtol=1e-12,max_nfev=300)
        error=float(np.max(np.abs(residual(opt.x))))
        seed=opt.x
        output=np.zeros(16);lib.wbr_geometry(np.ascontiguousarray(data.qpos[active]),output)
        corrected=np.zeros(16);lib.wbr_geometry_parameters(np.ascontiguousarray(data.qpos[active]),calibrated,corrected)
        supported=[i for i in range(1,model.nbody) if i not in wheels]
        mass=float(np.sum(model.body_mass[supported])); com=np.average(data.xipos[supported],axis=0,weights=model.body_mass[supported])
        inertia=0.
        for i in supported:
            R=data.ximat[i].reshape(3,3); Ic=R@np.diag(model.body_inertia[i])@R.T
            d=data.xipos[i]-com; inertia+=Ic[0,0]+model.body_mass[i]*(d[1]**2+d[2]**2)
        actual=[float(np.linalg.norm((data.xpos[w]-data.xpos[h])[[0,2]])) for h,w in zip(hips,wheels)]
        nominal=data.qpos.copy()
        passive=[j for j in movable if model.jnt_qposadr[j] not in active]
        paddr=[model.jnt_qposadr[j] for j in passive]
        plower=np.array([model.jnt_range[j,0] for j in passive]); pupper=np.array([model.jnt_range[j,1] for j in passive])
        def passive_error(q):
            data.qpos[paddr]=q; mujoco.mj_forward(model,data);return loops()
        numerical=np.zeros((2,2)); tendon_gradient=np.zeros(2); eps=1e-5
        for col in range(2):
            readings=[]
            for direction in (-1,1):
                data.qpos[:]=nominal;data.qpos[active[col]]+=direction*eps
                fit=least_squares(passive_error,nominal[paddr],bounds=(plower,pupper),gtol=1e-12,ftol=1e-12,xtol=1e-12)
                assert np.max(np.abs(passive_error(fit.x))) < 1e-7
                d=data.xpos[wheels[0]]-data.xpos[hips[0]]
                readings.append([np.linalg.norm(d[[0,2]]),np.arctan2(-d[0],-d[2]),data.ten_length[0]])
            derivative=(np.array(readings[1])-np.array(readings[0]))/(2*eps)
            numerical[:,col]=derivative[:2];tendon_gradient[col]=derivative[2]
        data.qpos[:]=nominal;mujoco.mj_forward(model,data)
        cpp=np.array([[corrected[3],corrected[5]],[corrected[4],corrected[6]]])
        jacobian_error=float(np.max(np.abs(numerical-cpp)))
        spring_force=data.actuator_force[model.actuator('left_gas_spring_actuator').id]
        spring_generalized=np.linalg.solve(numerical.T,spring_force*tendon_gradient)
        assert max(abs(corrected[1]-actual[0]),abs(corrected[9]-actual[1])) < 2e-6
        assert abs(corrected[2]-alpha) < 5e-6 and jacobian_error < 1e-4
        assert error < 1e-7 and abs(corrected[7]-spring_generalized[0]) < .02
        records.append({'requested_height_m':height,'requested_alpha_rad':alpha,'constraint_and_target_residual_m':error,
                        'joint_positions':{model.joint(j).name:float(data.qpos[model.jnt_qposadr[j]]) for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE},
                        'motor_q':data.qpos[active].tolist(),'mjcf_leg_length_m':actual,
                        'controller_leg_length_m':[output[1],output[9]],'controller_alpha_rad':[output[2],output[10]],
                        'controller_geometry_valid':[bool(output[0]),bool(output[8])],
                        'calibrated_length_m':[corrected[1],corrected[9]],
                        'calibrated_alpha_rad':[corrected[2],corrected[10]],
                        'vmc_jacobian_max_error':jacobian_error,
                        'mjcf_spring_generalized':[float(v) for v in spring_generalized],
                        'controller_spring_axis_force':float(corrected[7]),
                        'supported_mass_kg':mass,'locked_roll_inertia_kg_m2':float(inertia)})
    return {'mujoco_version':mujoco.mj_versionString(),'home_constraint_residual_m':home_residual,
            'xml_geometry_parameters':calibrated.tolist(),
            'poses':records,'note':'Constrained kinematic audit, not a closed-loop locomotion performance test'}


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--library',type=Path,default=Path('build/algorithm-tests/libsupport_test_bridge.dll' if os.name=='nt' else 'build/algorithm-tests/libsupport_test_bridge.so'))
    p.add_argument('--mjcf',type=Path,default=Path('../rm26_pnx_wbr_mjcf/mjmodel.xml'))
    p.add_argument('--output',type=Path,default=Path('tests/artifacts/support_verification.json'))
    args=p.parse_args();lib=library(args.library)
    report={'mjcf_sha256':hashlib.sha256(args.mjcf.read_bytes()).hexdigest(),
            'qp_comparison':qp_check(lib),'mjcf_audit':mjcf_audit(args.mjcf,lib)}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2)+'\n',encoding='utf8')
    print(json.dumps(report,indent=2))
