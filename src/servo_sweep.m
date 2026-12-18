% Servo sweep: rotates the ultrasonic sensor between 45 and 135 degrees
% Code of the "Servo" MATLAB Function block (final architecture).
% Paste it into the MATLAB Function block in Simulink to use it.

function ccr = servo_sweep(timer_val)

% Sweep servo between 45deg and 135deg using hardware timer
persistent last_time step_index
if isempty(last_time)
   last_time = timer_val;
   step_index = 0;
end

% Angle sequence: forward and backward sweep
angles = [45, 67.5, 90, 112.5, 135, 112.5, 90, 67.5, 45];

% Timer runs at 84MHz / 13000 = 6461.5 Hz
timer_freq = 6461.5;

% Each step lasts ~111ms (full cycle = 1s)
step_time = 0.111;
ticks_per_step = round(step_time * timer_freq);

% Check how many ticks passed since last step change
elapsed = double(timer_val) - double(last_time);

% Handle 16-bit counter overflow
if elapsed < 0
   elapsed = elapsed + 65536;
end

% Move to next position when enough time has passed
if elapsed >= ticks_per_step
   step_index = step_index + 1;
   if step_index >= length(angles)
       step_index = 0;
   end
   last_time = timer_val;
end

% Get current angle and convert to PWM value (500us = 0deg, 2500us = 180deg)
angle = angles(step_index + 1);
ccr = uint16(500 + round((angle / 180) * 2000));
end
