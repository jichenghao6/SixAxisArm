function [arm, grip] = workcell_reference( ...
    homeClock, taskClock, useTask, gripAllowed, homeT, homeRef, taskT, taskRef, jaw, releaseActive, openForceEachN, ...
    refMode, qStart, qGoal, splineS, splineDur, heldForFF, taskQ, taskDq, kp, kd, gravData, speedScale)
% Interpolate home/task feed-forward references, or compute bumpless spline & safe recovery references
% using exact 6-DOF analytical gravity feedforward matched to rigid-group CAD masses.
%#codegen
mode = round(refMode);
if mode == 1
    arm = interp1(taskT, taskRef, taskClock, 'linear');
    jawVal = interp1(taskT, jaw, taskClock, 'linear');
elseif mode == 2
    s = min(1, max(0, splineS));
    u = s^3 * (10 - 15*s + 6*s^2);
    q = qStart(:) + u * (qGoal(:) - qStart(:));
    if splineDur > 1e-6
        du = 30 * s^2 * (1 - s)^2 / splineDur;
        dq = du * (qGoal(:) - qStart(:));
    else
        dq = zeros(6, 1);
    end
    grav = arm_gravity_ff(q, heldForFF, gravData);
    arm = (kp(:) .* q + kd(:) .* dq + grav)';
    jawVal = 7.0 * double(gripAllowed > 0.5);
elseif mode == 3
    q = zeros(6, 1);
    dq = zeros(6, 1);
    for k = 1:6
        q(k) = interp1(taskT, taskQ(:, k), taskClock, 'linear');
        dq(k) = speedScale * interp1(taskT, taskDq(:, k), taskClock, 'linear');
    end
    grav = arm_gravity_ff(q, heldForFF, gravData);
    arm = (kp(:) .* q + kd(:) .* dq + grav)';
    jawVal = interp1(taskT, jaw, taskClock, 'linear');
else
    arm = interp1(homeT, homeRef, homeClock, 'linear');
    jawVal = 0;
end

if releaseActive > 0.5 && (gripAllowed < 0.5 || jawVal < 0.5 || mode >= 2)
    grip = -openForceEachN;
elseif mode >= 2 && gripAllowed > 0.5
    grip = 7.0;
elseif useTask > 0.5
    grip = gripAllowed * jawVal;
else
    grip = 0;
end
end

function tau = arm_gravity_ff(q, heldForFF, gravData)
% gravData is 7 x 7: cols 1..6 are [relOffset(3); com(3); mass], col 7 is [cubeOffInTool(3); 0; 0; 0; cubeMass].
% Joint axes order from arm-layout: [Z, Y, Y, X, Y, X] -> axis index [3, 2, 2, 1, 2, 1].
axisIdx = [3, 2, 2, 1, 2, 1];
R = zeros(3, 3, 6);
P = zeros(3, 6);
Rp = eye(3);
Pp = zeros(3, 1);
for j = 1:6
    off = gravData(1:3, j);
    pj = Pp + Rp * off;
    Rj = Rp * rot_ax(axisIdx(j), q(j));
    P(:, j) = pj;
    R(:, :, j) = Rj;
    Rp = Rj;
    Pp = pj;
end

comW = zeros(3, 7);
masses = zeros(7, 1);
for j = 1:6
    comW(:, j) = P(:, j) + R(:, :, j) * gravData(4:6, j);
    masses(j) = gravData(7, j);
end
comW(:, 7) = P(:, 6) + R(:, :, 6) * gravData(1:3, 7);
masses(7) = gravData(7, 7) * double(heldForFF > 0.5);

upG = [0; 0; 9.81];
tau = zeros(6, 1);
for j = 1:6
    axW = R(:, axisIdx(j), j);
    pj = P(:, j);
    acc = 0;
    for i = j:7
        if masses(i) > 0
            r = comW(:, i) - pj;
            acc = acc + dot(axW, cross(r, masses(i) * upG));
        end
    end
    tau(j) = acc;
end
end

function Rm = rot_ax(ax, ang)
c = cos(ang);
s = sin(ang);
if ax == 1
    Rm = [1 0 0; 0 c -s; 0 s c];
elseif ax == 2
    Rm = [c 0 s; 0 1 0; -s 0 c];
else
    Rm = [c -s 0; s c 0; 0 0 1];
end
end
