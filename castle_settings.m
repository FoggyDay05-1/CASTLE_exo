function s = castle_settings()
%CASTLE_SETTINGS  Every number you may want to change. Edit, save, press Run in a model or run run_everything.
%   Angles are knee bend in degrees (0 = straight leg). Torque: + straightens the knee, - bends it.
%   [measured] comes from data, [datasheet] from a manufacturer, [paper] from a publication, [guess] is an assumption.

% ---- WHO IS WALKING ----------------------------------------------------------------
s.person = 0;               % 0 = the walker of the OpenSim study (whole leg, used by the 3D model)
                            % 1 to 207 = a person from the open walking data (knee only, stance only)
s.step   = 1;               % which of that person's steps, 1 = first (ignored for person 0)
s.parts_from = 'settings';  % 'settings' = use the parts below.  'table' = use that person's tuned parts from data/tuned_parts.csv

% ---- THE RULES OF THE COMPARISON ---------------------------------------------------
s.support     = 0.50;       % the device supplies this share of the knee's own torque
s.band        = 0.15;       % allowed gap to the large motor, as a share of the large motor's peak torque
s.small_motor = 0.50;       % small motor's peak torque, as a share of the large motor's

% ---- DESIGN A: small motor on the knee joint, plus these parts ----------------------
% SPRING 1 is held through the whole stance phase and pulls towards one fixed knee angle.
s.A.spring1.stiffness = 12;     % N*m/rad   (0 removes the spring)
s.A.spring1.rest_deg  = 10;     % knee bend at which it is relaxed, degrees
s.A.spring1.acts      = 'both'; % 'both', 'straightening' or 'bending'. One-way = like a cable or ratchet, it cannot push back
% SPRING 2 is caught by a clutch: it starts from whatever angle the knee has when the clutch closes.
s.A.spring2.stiffness = 110;    % N*m/rad
s.A.spring2.close     = 12;     % clutch closes here, % of stance
s.A.spring2.open      = 86;     % clutch opens here, % of stance
s.A.spring2.acts      = 'both';
% DAMPER resists knee speed between two moments.
s.A.damper.strength   = 0;      % N*m per rad/s (0 = no damper, it did not help this walker)
s.A.damper.close      = 60;     % % of stance
s.A.damper.open       = 95;

% ---- DESIGN B: small motor away from the knee, pulling through a Bowden cable -------
s.B = s.A;                      % starts with the same parts as design A. Change any of them below, for example:
s.B.spring1.stiffness = 13;
s.B.spring1.rest_deg  = 15;
s.cable_efficiency    = 0.77;   % share of the torque that survives cable friction [paper: 0.68 to 0.79, PMC9352506]
s.cable_delay_ms      = 3;      % cable stretch makes the torque arrive this much later [guess]

% ---- HOW REAL THE PARTS ARE ---------------------------------------------------------
s.clutch_late_ms  = 0;          % every clutch closes and opens this late. Try 30 and 60 [paper: about 60 ms uncorrected, Shamaei 2014]
s.clutch_fade_ms  = 40;         % a clutch lets go gradually over this time. Try 5 to see the kick of a sudden release [guess]
s.strap_stiffness = 304;        % N*m/rad, softness of straps and flesh [paper: 81 to 304, Shamaei 2014]
s.motor_delay_ms  = 1;          % time for the motor to build up torque [guess]

% ---- SIZES, ONLY FOR THE 3D PICTURE AND THE WEIGHT TABLE -----------------------------
%                    diameter  thickness  weight   price
%                    m         m          kg       USD
s.large_motor_part = [0.098    0.0617     0.960    698.90];   % CubeMars AK10-9, 48 N*m peak  [datasheet]
s.small_motor_part = [0.098    0.0385     0.485    479.90];   % CubeMars AK80-9, 18 N*m peak  [datasheet]
s.clutched_spring_part = [0.030 0.150     0.300     60.00];   % one spring with its clutch, lying along the thigh (thickness = its length) [guess]
s.knee_pulley_part = [0.100    0.012      0.050     10.00];   % the wheel at the knee that the springs pull on [guess]
s.cable_part       = [0.008    0.450      0.250     40.00];   % Bowden cable pair and pulleys  [guess]
s.frame_part       = [0.030    0.005      0.800     60.00];   % bar width and thickness, with cuffs [guess]
end
