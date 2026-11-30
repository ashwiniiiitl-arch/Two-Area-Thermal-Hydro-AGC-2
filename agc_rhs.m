function dx = agc_rhs(t,x,p)
%AGC_RHS State equations for the two-area thermal-hydro AGC system.
% Save this function in a separate file named agc_rhs.m.
%
% State vector:
% x(1)  = Area 1 frequency deviation (Hz)
% x(2)  = Area 2 frequency deviation (Hz)
% x(3)  = Tie-line power deviation (pu)
% x(4)  = Thermal governor state
% x(5)  = Thermal turbine state
% x(6)  = Thermal reheat state
% x(7)  = Hydro governor state
% x(8)  = Hydro water-column state
% x(9)  = Integral of ACE1
% x(10) = Integral of ACE2

df1 = x(1); df2 = x(2); ptie = x(3);
g1 = x(4); turbine1 = x(5); reheat1 = x(6);
g2 = x(7); water2 = x(8);
z1 = x(9); z2 = x(10);

% Load disturbance
dPL1 = 0; dPL2 = 0;
if t >= p.load_step_time
    if p.load_step_area == 1
        dPL1 = p.load_step_pu;
    elseif p.load_step_area == 2
        dPL2 = p.load_step_pu;
    else
        error('load_step_area must be 1 or 2.');
    end
end

% Area control errors and integral AGC commands
ACE1 = p.B1*df1 + ptie;
ACE2 = p.B2*df2 - ptie;
u1 = -p.Ki1*z1;
u2 = -p.Ki2*z2;

% Area 1: thermal governor and reheat turbine
dg1 = (-g1 - df1/p.R1 + u1)/p.Tg1;
dturbine1 = (g1 - turbine1)/p.Tt1;
dreheat1 = (turbine1 - reheat1)/p.Tr1;
Pm1 = p.Fh*turbine1 + (1-p.Fh)*reheat1;

% Area 2: hydro governor and water-column model
dg2 = (-g2 - df2/p.R2 + u2)/p.Tg2;
% Realization of Gw(s) = (1 - Tw*s)/(1 + 0.5*Tw*s)
dwater2 = (g2 - water2)/(0.5*p.Tw);
Pm2 = 2*water2 - g2;

% Frequency and tie-line dynamics
ddf1 = p.f0/(2*p.H1)*(Pm1 - dPL1 - p.D1*df1 - ptie);
ddf2 = p.f0/(2*p.H2)*(Pm2 - dPL2 - p.D2*df2 + ptie);
dptie = 2*pi*p.T12*(df1 - df2);

% Integrators
dz1 = ACE1;
dz2 = ACE2;

dx = [ddf1; ddf2; dptie; dg1; dturbine1; dreheat1; ...
      dg2; dwater2; dz1; dz2];
end
