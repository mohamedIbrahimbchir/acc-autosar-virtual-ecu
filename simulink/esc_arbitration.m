function [a_cmd, a_acc_used] = esc_arbitration(a_acc, a_aeb, brake_pedal, accel_pedal, a_brake, a_accel, acc_force)
% ESC_ARBITRATION  ESC / brake-control arbitration (vehicle side, separate item).
%   ACC-V-004: ACC deceleration requests are limited to the ACC authority (>= -5 m/s^2)
%              whatever ACC requests; the AEB path is NOT limited.
%   AEB-008  : while AEB brakes (a_aeb < 0) final request = min(ACC limited, AEB): AEB
%              overrides ACC; AEB idle (0) does not clip positive ACC requests (fix Stage 11c).
%   Driver   : brake pedal -> min with the driver brake demand (does not cancel AEB);
%              accelerator only acts while AEB is not braking.
%   acc_force: test input, ACC output replaced by -9 m/s^2 (simulated ACC fault, C-01 test).
% Used by both plant variants (KINEMATIC choice of the harness plant and vehicle_model.slx).
%#codegen
if acc_force > 0.5
  a_acc = -9;
end
a_acc_used = max(a_acc, -5);
a_cmd = a_acc_used;
if a_aeb < 0, a_cmd = min(a_cmd, a_aeb); end
if brake_pedal > 0.5
  a_cmd = min(a_cmd, a_brake);
elseif accel_pedal > 0.5 && a_aeb >= 0
  a_cmd = max(a_cmd, a_accel);
end
end
