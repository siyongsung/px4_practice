clear; clc; close all;
import casadi.*

%% settings
GAINS = [1.0 1.25 1.5];      % magnitude factors to run
WIND  = 12.8;                % wind speed of the fan schedule [m/s]
T_END = 35;                  % length of the run [s]

% vehicle
m = 1.9;  g = 9.81;  rho = 1.225;  CdA = 0.083;  tau = 0.25;  T_h = 0.639;

% NMPC
dt = 0.1;  N = 20;                                % prediction step [s], number of steps
Q  = diag([60 60 80  1 1 1  0.1 0.1 0.1  10 10 10]);
R  = diag([0.01 10 10 10]);
QN = 3*Q;
TILT_MAX = deg2rad(45);                           % limit on the roll and pitch setpoints
T_MIN = 0.35/T_h*m*g;  T_MAX = 0.92/T_h*m*g;      % thrust limits [N]
INT_MAX = [3; 3; 1];                              % bounds on the integral states [m s]
CTRL_DT = 0.02;                                   % control period [s] (50 Hz)

p_ref = [0; 0; 1];                                % hover position [m]
x_ref = [p_ref; zeros(9,1)];                      % reference state
u_h   = [m*g; 0; 0; 0];                           % hover input

f = vehicle_model(m, g, rho, CdA, tau, p_ref);

%% NMPC (Equation 3.4)
opti = Opti();
X  = opti.variable(12, N+1);                      % predicted states
U  = opti.variable(4, N);                         % thrust, roll, pitch and yaw setpoints
X0 = opti.parameter(12, 1);                       % current state
W  = opti.parameter(3, N);                        % wind preview, one value per step
J  = 0;
for k = 1:N
    e  = X(:,k) - x_ref;  du = U(:,k) - u_h;
    J  = J + dt*(e'*Q*e + du'*R*du);
    opti.subject_to(X(:,k+1) == rk4(f, X(:,k), U(:,k), W(:,k), dt));
end
eN = X(:,N+1) - x_ref;
J  = J + eN'*QN*eN;
opti.minimize(J);
opti.subject_to(X(:,1) == X0);
opti.subject_to(U(1,:) >= T_MIN);      opti.subject_to(U(1,:) <= T_MAX);
opti.subject_to(U(2,:) >= -TILT_MAX);  opti.subject_to(U(2,:) <= TILT_MAX);
opti.subject_to(U(3,:) >= -TILT_MAX);  opti.subject_to(U(3,:) <= TILT_MAX);
opti.subject_to(U(4,:) == 0);                     % yaw setpoint held at the reference
opts = struct;  opts.print_time = 0;  opts.ipopt.print_level = 0;
opts.ipopt.max_iter = 200;  opts.ipopt.acceptable_tol = 1e-4;
opti.solver('ipopt', opts);

%% run each magnitude factor
t = (0:CTRL_DT:T_END)';
n = numel(t);
x_err = zeros(n, numel(GAINS));  pitch = x_err;  thrust = x_err;
for ig = 1:numel(GAINS)
    gain = GAINS(ig);
    x  = x_ref;                                   % start at hover
    Xg = repmat(x_ref, 1, N+1);  Ug = repmat(u_h, 1, N);   % first guess for the solver
    n_fail = 0;
    for i = 1:n
        % integral states: accumulated at each control step and clipped, as in the flight code
        x(10:12) = min(max(x(10:12) + (x(1:3) - p_ref)*CTRL_DT, -INT_MAX), INT_MAX);

        % preview over the horizon: the scheduled wind times the magnitude factor
        Wp = zeros(3, N);
        for k = 1:N
            Wp(1,k) = -gain*fan_wind(t(i) + (k-1)*dt, WIND);
        end

        % solve and take the first input
        opti.set_value(X0, x);    opti.set_value(W, Wp);
        opti.set_initial(X, Xg);  opti.set_initial(U, Ug);
        try
            sol = opti.solve();
            Xg  = sol.value(X);  Ug = sol.value(U);
            u   = Ug(:,1);
        catch
            u = u_h;  n_fail = n_fail + 1;        % solver failed: hover input, as in the flight code
        end

        x_err(i,ig)  = 100*(x(1) - p_ref(1));     % [cm], positive toward the fan wall
        pitch(i,ig)  = rad2deg(x(8));             % [deg], negative = tilted into the wind
        thrust(i,ig) = u(1)/(m*g)*T_h;            % normalized thrust command (Equation 2.5)

        % vehicle: it feels the scheduled wind itself, not the preview
        w  = [-fan_wind(t(i), WIND); 0; 0];
        xn = full(rk4(f, x, u, w, CTRL_DT));
        x  = [xn(1:9); x(10:12)];                 % integral states are kept by the loop
    end
    % peak error as in Chapter 5: largest distance from the hover point between 3 and 12 s
    e = x_err(t >= 3 & t <= 12, ig);
    [~, ip] = max(abs(e));
    fprintf('g = %.2f: peak x error %+.1f cm, solver failures %d\n', gain, e(ip), n_fail);
end

%% plot
figure;
subplot(3,1,1); plot(t, x_err);  grid on; ylabel('x error (cm)'); legend("g = " + GAINS, 'Location', 'best');
subplot(3,1,2); plot(t, pitch);  grid on; ylabel('pitch (deg)');
subplot(3,1,3); plot(t, thrust); grid on; ylabel('thrust command'); xlabel('t (s)');

%% functions
function f = vehicle_model(m, g, rho, CdA, tau, p_ref)
    % States: position, velocity, roll, pitch, yaw, integral of the position error.
    % Inputs: thrust [N] and the roll, pitch and yaw setpoints. w is the wind.
    import casadi.*
    x = MX.sym('x', 12);  u = MX.sym('u', 4);  w = MX.sym('w', 3);
    px=x(1); py=x(2); pz=x(3); vx=x(4); vy=x(5); vz=x(6); phi=x(7); th=x(8); psi=x(9);
    T=u(1); phic=u(2); thc=u(3); psic=u(4);
    k  = 0.5*rho*CdA/m;                               % drag acceleration = -k*|vr|*vr
    vr = [vx; vy; vz] - w;                            % velocity relative to the air
    vn = sqrt(vr(1)^2 + vr(2)^2 + vr(3)^2 + 0.01);    % small constant keeps it smooth at zero
    ax = -(T/m)*(cos(phi)*sin(th)*cos(psi) + sin(phi)*sin(psi)) - k*vn*vr(1);
    ay = -(T/m)*(cos(phi)*sin(th)*sin(psi) - sin(phi)*cos(psi)) - k*vn*vr(2);
    az =  (T/m)*cos(phi)*cos(th) - g                            - k*vn*vr(3);
    rhs = [vx; vy; vz; ax; ay; az; ...
           (phic - phi)/tau; (thc - th)/tau; (psic - psi)/tau; ...
           px - p_ref(1); py - p_ref(2); pz - p_ref(3)];
    f = Function('f', {x, u, w}, {rhs});
end

function ws = fan_wind(t, wmax)
    % fan command at 3 s, the wind starts 2.4 s later and rises at 4.9 m/s^2;
    % command removed at 23 s, the wind holds 0.41 s and falls at 2 m/s^2.
    t_rise = 3 + 2.4;  t_fall = 23 + 0.41;
    if t < t_rise
        ws = 0;
    elseif t < t_fall
        ws = min(wmax, 4.9*(t - t_rise));
    else
        ws = max(0, wmax - 2*(t - t_fall));
    end
end

function x1 = rk4(f, x, u, w, h)
    % One fourth-order Runge-Kutta step of length h, with the wind held over the step.
    k1 = f(x,          u, w);
    k2 = f(x + h/2*k1, u, w);
    k3 = f(x + h/2*k2, u, w);
    k4 = f(x + h*k3,   u, w);
    x1 = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
end
