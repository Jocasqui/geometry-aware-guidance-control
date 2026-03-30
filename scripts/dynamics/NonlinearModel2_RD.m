function XDOT = NonlinearModel2_RD(X, InputControl_U)
% code signing: X (9x1), InputControl_U (4x1) = Thrust in [N]
P = Simulink.data.evalinGlobal(bdroot,'P');
XDOT = NonlinearModel2_core(X, InputControl_U, P);
end