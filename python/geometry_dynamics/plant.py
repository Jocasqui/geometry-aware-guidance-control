"""CP-D01: rigid-body plant, independent of GNC and optimisation.
SI; right-handed body +X forward, +Z thrust, inertial +Z up.
State [position_I(3), velocity_B(3), quaternion_IB(wxyz,4), omega_B(3)].
Quaternion maps body to inertial. All rotor locations are CoM-relative.
"""
from dataclasses import dataclass
import numpy as np


def checked(x, shape, name):
    a = np.array(x, dtype=float, copy=True)
    if a.shape != shape or not np.isfinite(a).all():
        raise ValueError(f"Invalid {name}: expected finite {shape}")
    return a


def inertia(x, allow_point=False):
    a = checked(x, (3, 3), "inertia")
    if not np.allclose(a, a.T, rtol=0, atol=1e-12):
        raise ValueError("Inertia must be symmetric")
    ev = np.linalg.eigvalsh(a)
    if ev[0] < -1e-12 or (not allow_point and ev[0] <= 0):
        raise ValueError("Nonphysical principal moments")
    if ev[-1] > ev[0] + ev[1] + 1e-12:
        raise ValueError("Principal moments violate triangle inequality")
    return a


def mass_properties(masses, centres, tensors):
    """Parts' centres and own-CoM inertia tensors expressed in body axes.
    Returns total mass, assembly CoM relative to the input datum, and
    full inertia about assembly CoM. A rotated part tensor is R J R.T.
    """
    m = np.asarray(masses, dtype=float)
    if m.ndim != 1 or not m.size or not np.isfinite(m).all() or np.any(m <= 0):
        raise ValueError("Component masses must be finite and positive")
    r = checked(centres, (len(m), 3), "component centres")
    j = checked(tensors, (len(m), 3, 3), "component tensors")
    total = float(m.sum())
    com = m @ r / total
    J = np.zeros((3, 3))
    for mi, ri, ji in zip(m, r - com, j):
        J += inertia(ji, allow_point=True) + mi * ((ri @ ri)*np.eye(3) - np.outer(ri, ri))
    return total, com, inertia(J)


def rotation(q):
    q = checked(q, (4,), "quaternion")
    n = np.linalg.norm(q)
    if n < 1e-12:
        raise ValueError("Zero quaternion")
    w, x, y, z = q/n
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


def quaternion_rate(q, omega):
    return .5*np.r_[-q[1:] @ omega, q[0]*omega + np.cross(q[1:], omega)]


def dissipative_matrix(x, name):
    a = checked(x, (3, 3), name)
    if np.min(np.linalg.eigvalsh((a+a.T)/2)) < -1e-12:
        raise ValueError(f"{name} generates energy")
    return a


@dataclass(frozen=True)
class Plant:
    m: float
    J: np.ndarray
    rotor_r: np.ndarray
    rotor_axis: np.ndarray
    reaction_sign: np.ndarray
    kq_over_t: np.ndarray
    Dv: np.ndarray
    Dw: np.ndarray
    C2: np.ndarray  # axiswise quadratic drag, kg/m; zero until identified
    g: float = 9.81

    def __post_init__(self):
        if not np.isfinite([self.m, self.g]).all() or self.m <= 0 or self.g <= 0:
            raise ValueError("Invalid mass or gravity")
        fields = {"J": inertia(self.J), "rotor_r": checked(self.rotor_r, (4,3), "rotor_r"),
                  "rotor_axis": checked(self.rotor_axis, (4,3), "rotor_axis"),
                  "reaction_sign": checked(self.reaction_sign, (4,), "reaction_sign"),
                  "kq_over_t": checked(self.kq_over_t, (4,), "kq_over_t"),
                  "Dv": dissipative_matrix(self.Dv,"Dv"), "Dw": dissipative_matrix(self.Dw,"Dw"),
                  "C2": checked(self.C2, (3,), "C2")}
        if not np.allclose(np.linalg.norm(fields["rotor_axis"],axis=1),1,rtol=0,atol=1e-10):
            raise ValueError("Rotor axes must be unit vectors")
        if not np.isin(fields["reaction_sign"],[-1,1]).all():
            raise ValueError("Reaction-torque signs must be +/-1")
        if np.any(fields["kq_over_t"] < 0) or np.any(fields["C2"] < 0):
            raise ValueError("Negative drag or reaction magnitude")
        for name, a in fields.items():
            a.setflags(write=False)
            object.__setattr__(self, name, a)

    def propulsive_wrench(self, T):
        """Actual rotor thrusts [N] -> [force_B, moment_B about CoM]."""
        T = checked(T, (4,), "actual thrust")
        if np.any(T < 0):
            raise ValueError("Negative actual thrust in fixed-pitch model")
        F = T[:, None]*self.rotor_axis
        Q = (self.reaction_sign*self.kq_over_t*T)[:,None]*self.rotor_axis
        return F.sum(axis=0), (np.cross(self.rotor_r,F)+Q).sum(axis=0)

    def aerodynamic_wrench(self, v_air_B, omega_B):
        v = checked(v_air_B,(3,),"air-relative velocity")
        w = checked(omega_B,(3,),"body rate")
        return -self.Dv@v-self.C2*np.abs(v)*v, -self.Dw@w

    def rhs(self, state, T, wind_I=None, external_wrench_B=None):
        s = checked(state,(13,),"state")
        v,q,w = s[3:6],s[6:10],s[10:13]
        R = rotation(q)
        wind = np.zeros(3) if wind_I is None else checked(wind_I,(3,),"wind_I")
        ext = np.zeros(6) if external_wrench_B is None else checked(external_wrench_B,(6,),"external wrench")
        F,Q = self.propulsive_wrench(T)
        Fa,Qa = self.aerodynamic_wrench(v-R.T@wind,w)
        vd = R.T@np.array([0.,0.,-self.g])+(F+Fa+ext[:3])/self.m-np.cross(w,v)
        wd = np.linalg.solve(self.J,Q+Qa+ext[3:]-np.cross(w,self.J@w))
        return np.r_[R@v,vd,quaternion_rate(q,w),wd]


def dictionary_reference():
    """Literal source dictionary, not a fully calibrated racing plant.
    kM=0.6 N m/N is inherited and explicitly unverified.
    Motor order matches buildP; signs are body reaction-torque signs.
    """
    a = .125/np.sqrt(2)
    return Plant(.38,np.diag([.0021,.0021,.0041]),
                 np.array([[a,a,0],[a,-a,0],[-a,-a,0],[-a,a,0]]),
                 np.tile([0.,0.,1.],(4,1)),np.array([1.,-1.,1.,-1.]),
                 np.full(4,.6),np.diag([.15,.15,.25]),np.diag([.01,.01,.014]),np.zeros(3))


def actuator_rate(T, command, gain_N=9.0519, tau_s=.060538, limit_N=None):
    """Identified first-order thrust lag. NOT an RPM/electrical model.
    Normalized input 0..1. Separate optional target cap; legacy SLX
    output saturation is not reproduced by this cap during transients.
    """
    T = checked(T,(4,),"thrust state")
    u = checked(command,(4,),"normalized command")
    if not np.isfinite([gain_N,tau_s]).all() or gain_N <= 0 or tau_s <= 0 or np.any(T < 0):
        raise ValueError("Invalid actuator parameter or state")
    cap = gain_N if limit_N is None else float(limit_N)
    if not np.isfinite(cap) or not 0 < cap <= gain_N:
        raise ValueError("Invalid thrust target limit")
    return (np.minimum(cap,gain_N*np.clip(u,0,1))-T)/tau_s
