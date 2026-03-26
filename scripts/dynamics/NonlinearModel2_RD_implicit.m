function F_values = NonlinearModel2_RD_implicit(Xdot, X, InputControl_U)
% Coherente con la API: InputControl_U = T (N)
% F(Xdot,X,U) = f(X,U) - Xdot
F_values = NonlinearModel2_RD(X, InputControl_U) - Xdot;
end
