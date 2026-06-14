function [ydot] = Wheel_Pendulum(t, y, u)
    % Initialize output
    ydot = zeros(4,1);
    
    % Constants
    g = 9.8;        % Gravity
    lp = 0.095;     % Pendulum length
    mp = 0.187 + 0.14;     % Pendulum mass
    mw = 0.036;     % Wheel mass
    Rm = 5.2;       % Motor resistance
    Rw = 0.0216;    % Wheel radius
    Iw = (1/2) * mw * Rw^2; % Wheel inertia
    Kb = 0.495;     % Motor back EMF constant
    Kt = 0.32;      % Motor torque constant
    V = u;   
    

    % State variables
    x = y(1); xdot = y(2); alpha = y(3); alphadot = y(4);

    Tm = (Kt/Rm)*(V-Kb*((-xdot/Rw)-alphadot));
    % Constraint matrix C and force vector b
    C = [mw 0 -1 0 1 0;
         0 0 0 1 0 -1;
         -Iw/Rw 0 0 0 Rw 0;
         mp -mp*lp*cos(alpha) 1 0 0 0;
         0 -mp*lp*sin(alpha) 0 1 0 0;
         0 0 -lp*cos(alpha) -lp*sin(alpha) 0 0];
     
    b = [0; 
         mw*g; 
         Tm; 
         -mp*(alphadot^2)*lp*sin(alpha); 
         -mp*g+mp*(alphadot^2)*lp*cos(alpha); 
         Tm];
     
    % Solve for Z
    Z = C\b;

    % State derivatives
    ydot(1) = xdot;
    ydot(2) = Z(1);
    ydot(3) = alphadot;
    ydot(4) = Z(2); 
end
