% Ultrasonic sonar: obstacle detection and state generation
% Code of the "Sonar" MATLAB Function block (final architecture).
% Paste it into the MATLAB Function block in Simulink to use it.

function [stato, contatore_out] = fcn(obstacledistance, timer_val)
%#codegen
% State machine for obstacle avoidance behavior
% States: 0 = line following, 1 = waiting, 2 = reverse, 3 = forward search
persistent stato_corrente
persistent contatore
persistent prima_esecuzione
persistent last_time

% Timer runs at 84MHz / 13000 = 6461.5 Hz
TIMER_FREQ = 6461.5;

% Timing parameters in seconds
WAIT_TIME = 3.0;
REVERSE_TIME = 1.5;
FORWARD_STEER_TIME = 1.0;

% Convert to ticks
WAIT_TICKS = round(WAIT_TIME * TIMER_FREQ);
REVERSE_TICKS = round(REVERSE_TIME * TIMER_FREQ);
FORWARD_STEER_TICKS = round(FORWARD_STEER_TIME * TIMER_FREQ);
OBSTACLE_THRESH = 10000;

% Init on first run
if isempty(prima_esecuzione)
   stato_corrente = 0;
   contatore = 0;
   last_time = timer_val;
   prima_esecuzione = 1;
end

% Calculate elapsed ticks since last update
elapsed = double(timer_val) - double(last_time);

% Handle 16-bit counter overflow
if elapsed < 0
   elapsed = elapsed + 65536;
end

% Accumulate elapsed ticks
contatore = contatore + elapsed;
last_time = timer_val;
obstacle_detected = (obstacledistance < OBSTACLE_THRESH);
switch stato_corrente
   case 0  % Normal line following
       if obstacle_detected
           stato_corrente = 1;
           contatore = 0;
       end
   case 1  % Obstacle detected, wait before reacting
       if ~obstacle_detected
           stato_corrente = 0;
           contatore = 0;
       else
           if contatore >= WAIT_TICKS
               stato_corrente = 2;
               contatore = 0;
           end
       end
   case 2  % Reversing away from obstacle
       if contatore >= REVERSE_TICKS
           stato_corrente = 3;
           contatore = 0;
       end
   case 3  % Moving forward, looking for the line
       if obstacle_detected
           stato_corrente = 1;
           contatore = 0;
       elseif contatore >= FORWARD_STEER_TICKS
           stato_corrente = 0;
           contatore = 0;
       end
   otherwise
       stato_corrente = 0;
       contatore = 0;
end
stato = stato_corrente;
contatore_out = contatore;
end
