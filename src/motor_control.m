% Motor control: PD line following + state-based obstacle handling
% Code of the "Motors" MATLAB Function block (final architecture).
% Paste it into the MATLAB Function block in Simulink to use it.

function [R2, motor1, R1, A1, motor2, A2] = fcn(stato, in1, in2, in3, in4, in5)
%#codegen
% Motor control with PD line following and state-based obstacle handling
%
% Inputs:
%   stato - State from sonar state machine:
%           0 = line following, 1 = stop, 2 = reverse, 3 = forward search
%   in1..in5 - IR sensor readings (left to right)
%
% Outputs:
%   R1, A1, motor1 - Motor 1 (R1=reverse, A1=forward, motor1=speed)
%   R2, A2, motor2 - Motor 2 (R2=reverse, A2=forward, motor2=speed)
% Force scalar inputs
stato = double(stato(1));
in1 = double(in1(1));
in2 = double(in2(1));
in3 = double(in3(1));
in4 = double(in4(1));
in5 = double(in5(1));

% Persistent variables for PD controller
persistent last_correction
persistent prev_error
persistent first_run
persistent prev_motor1
persistent prev_motor2

% PD gains
Kp = 600.0;
Kd = 18.0;
dt = 0.01;

% Speed settings
base_speed_m1 = 4100.0;
c = 1.08;                          % Motor 2 compensation factor
base_speed_m2 = base_speed_m1 * c;
search_speed = 7700.0;
reverse_speed = 6000.0;
max_speed = 10000.0;
min_speed = 0.0;

% Steering
steer_factor = 0.7;

% Correction filter and asymmetry
beta = 0.99;                       % Low-pass filter coefficient
s = 0.25;                          % Asymmetric correction factor

% Init
if isempty(first_run)
   last_correction = 0.0;
   prev_error = 0.0;
   first_run = 1.0;
   prev_motor1 = base_speed_m1;
   prev_motor2 = base_speed_m2;
end

% Default outputs (stopped)
R1 = 0.0; R2 = 0.0;
A1 = 0.0; A2 = 0.0;
motor1 = 0.0; motor2 = 0.0;
switch stato
   case 0  % Line following with PD control
       A1 = 1.0; A2 = 1.0;
       R1 = 0.0; R2 = 0.0;

       % Weighted error from sensor array
       sensor_sum = in1 + in2 + in3 + in4 + in5;
       if sensor_sum > 0.0
           error_val = (2.2*in1 + 1.4*in2 + 0.0*in3 - 1.4*in4 - 2.2*in5) / sensor_sum;
       else
           error_val = 0.0;
       end

       % PD terms
       P = Kp * error_val;
       D = Kd * (error_val - prev_error) / dt;
       correction = P + D;
       prev_error = error_val;

       % If line is lost, keep last known correction
       if sensor_sum < 0.01
           correction = last_correction;
       else
           last_correction = correction;
       end

       % Apply correction with asymmetric steering
       if error_val > 0.01

           % Drifting left -> steer right
           motor1 = base_speed_m1 + correction * s;
           motor2 = base_speed_m2 - correction;
       elseif error_val < -0.01

           % Drifting right -> steer left
           motor1 = base_speed_m1 + correction;
           motor2 = base_speed_m2 - correction * s;
       else
           motor1 = base_speed_m1;
           motor2 = base_speed_m2;
       end

       % Clamp speeds
       if motor1 > max_speed, motor1 = max_speed; end
       if motor1 < min_speed, motor1 = min_speed; end
       if motor2 > max_speed, motor2 = max_speed; end
       if motor2 < min_speed, motor2 = min_speed; end

       % Smooth output with low-pass filter
       motor1 = beta * motor1 + (1.0 - beta) * prev_motor1;
       motor2 = beta * motor2 + (1.0 - beta) * prev_motor2;
       prev_motor1 = motor1;
       prev_motor2 = motor2;
   case 1  % Stopped, waiting for obstacle to clear
       A1 = 0.0; A2 = 0.0;
       R1 = 0.0; R2 = 0.0;
       motor1 = 0.0; motor2 = 0.0;
       prev_error = 0.0;
   case 2  % Reversing with one wheel to turn away
       A1 = 0.0; A2 = 0.0;
       R1 = 1.0; R2 = 1.0;
       motor1 = reverse_speed;
       motor2 = 0;
       prev_error = 0.0;
       last_correction = 0.0;
   case 3  % Forward search, steering to find the line again
       A1 = 1.0; A2 = 1.0;
       R1 = 0.0; R2 = 0.0;
       motor1 = search_speed * c;
       motor2 = search_speed;

       % Check if line was found, reset PD for clean handoff
       sensor_sum = in1 + in2 + in3 + in4 + in5;
       if sensor_sum > 0.0
           prev_motor1 = base_speed_m1;
           prev_motor2 = base_speed_m2;
           prev_error = 0.0;
           last_correction = 0.0;
       end
   otherwise
       A1 = 0.0; A2 = 0.0;
       R1 = 0.0; R2 = 0.0;
       motor1 = 0.0; motor2 = 0.0;
end

% Ensure scalar double outputs
motor1 = double(motor1);
motor2 = double(motor2);
R1 = double(R1);
R2 = double(R2);
A1 = double(A1);
A2 = double(A2);
end
