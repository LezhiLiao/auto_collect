"""Intersect reference-model bounds with independently verified controller limits."""
import numpy as np

def controller_bounds(cfg, lower, upper):
    lower=np.array(lower,dtype=float);upper=np.array(upper,dtype=float)
    if cfg.get('mode')!='real':return lower,upper
    robot=cfg['robot'];evidence=robot.get('model_evidence',{});limits=robot.get('controller_joint_limits') or {}
    if evidence.get('controller_joint_limits_verified') is not True or not limits.get('source'):
        raise ValueError('Real robot requires independently verified controller_joint_limits and source; FK agreement does not verify limits')
    lo=np.array(limits.get('lower_rad',[]),dtype=float);hi=np.array(limits.get('upper_rad',[]),dtype=float)
    margin=float(limits.get('margin_rad',.02))
    if lo.shape!=lower.shape or hi.shape!=upper.shape or not np.isfinite(np.r_[lo,hi,margin]).all() or margin<0 or np.any(lo>=hi):
        raise ValueError('Invalid controller joint limits or joint order/length')
    lo=np.maximum(lower,lo+margin);hi=np.minimum(upper,hi-margin)
    q=np.array(robot['initial_q'],dtype=float)
    if np.any(lo>=hi) or q.shape!=lo.shape or not np.isfinite(q).all() or np.any(q<lo) or np.any(q>hi):
        raise ValueError('Empty model/controller limit intersection or initial_q outside effective limits')
    return lo,hi
