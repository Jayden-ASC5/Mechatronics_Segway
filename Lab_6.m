% u = 0.1;
% x0 = [0; 0; (210/180)*pi; 0];  % Initial conditions
% 
% % % Anonymous function to pass u into Wheel_Pendulum
% [t, x] = ode45(@(t, y) Wheel_Pendulum(t, y, u), [0 30], x0);
% figure;
% plot(t,x(:,1))
% xlabel("time (s)")
% ylabel('Position (m)')
% title('Wheel Pendulum at 90 degrees position response (J Smith)')
% hold off
% 
% figure;
% plot(t,x(:,3)*180/pi)
% xlabel("time (s)")
% ylabel('Angle (deg)')
% title('Wheel Pendulum at 90 degrees angle response (J Smith)')

xs = [0;0;0;0];
Ts = 0;

[A, B] = GetLinModFtxu(@Wheel_Pendulum,0,xs,Ts);

Aint = [A(1,1) A(1,2) A(1,3) A(1,4) 0;
        A(2,1) A(2,2) A(2,3) A(2,4) 0;
        A(3,1) A(3,2) A(3,3) A(3,4) 0;
        A(4,1) A(4,2) A(4,3) A(4,4) 0;
        1 0 0 0 0];
Bint = [B(1,1); B(2,1); B(3,1); B(4,1); 0];

R = 1;
%Q = 100*eye(4,4);
Q = 100*eye(5,5);
Q(3,3) = 100;
Q(4,4) = 100;
Q(5,5) = 10;
% 
K_lqi = -lqr(Aint,Bint,Q,R);
Rw = 0.0216;
% 
% % x0 = [0;0;5/(180/pi);0];
% % xr = [0;0;0;0];
% % sim("Segway_FSF")
% 
% % figure;
% % plot(ans.t,ans.x(:,1))
% % xlabel("time (s)")
% % ylabel('Position (m)')
% % title('Wheel Pendulum at 90 degrees position response (J Smith)')
% % hold off
% % 
% % figure;
% % plot(ans.t,ans.x(:,3)*180/pi)
% % xlabel("time (s)")
% % ylabel('Angle (deg)')
% % title('Wheel Pendulum at 90 degrees angle response (J Smith)')
% % 
% % figure;
% % plot(ans.t,ans.u)