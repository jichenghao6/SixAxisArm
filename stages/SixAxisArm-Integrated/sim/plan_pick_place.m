function plan = plan_pick_place(robot, padCenter)
%PLAN_PICK_PLACE Plan a top-down 40 mm cube transfer with fixed tool attitude.
plan.Pick = [0.250, 0.090, 0.0201];
plan.Place = [0.232, 0.184, 0.0200];
plan.CubeSide = 0.040;
plan.CubeMass = 0.120;
plan.TableHeight = 0.000;
plan.CloseWindow = [1.65, 2.10];
plan.LiftWindow = [2.65, 3.85];
plan.TransferWindow = [3.85, 5.35];
plan.ReleaseWindow = [7.15, 7.65];
plan.StopTime = 8.90;

graspHeight = 0.031;
safeHeight = 0.135;
pick = plan.Pick(1:2);
place = plan.Place(1:2);
times = [0, 1.50, plan.LiftWindow, plan.TransferWindow(2), ...
    6.80, 7.78, plan.StopTime];
waypoints = [pick, safeHeight; pick, graspHeight; pick, graspHeight; ...
    pick, safeHeight; place, safeHeight; place, graspHeight; ...
    place, graspHeight; place, safeHeight];

plan.Time = (0:0.01:plan.StopTime)';
position = interp1(times, waypoints, plan.Time, 'previous');
for index = 1:numel(times)-1
    active = plan.Time >= times(index) & plan.Time <= times(index+1);
    phase = (plan.Time(active) - times(index)) / (times(index+1) - times(index));
    position(active,:) = waypoints(index,:) + smoothStep(phase) .* ...
        (waypoints(index+1,:) - waypoints(index,:));
end
plan.PadPosition = position;
plan.ToolRotation = [0 0 1; 0 1 0; -1 0 0];

ik = inverseKinematics('RigidBodyTree', robot, 'SolverAlgorithm', 'LevenbergMarquardt');
ik.SolverParameters.AllowRandomRestart = false;
ik.SolverParameters.SolutionTolerance = 1e-9;
configuration = [0.0; 0.45; 0.1; 0.0; 1.02; 0.0];
plan.Angles = zeros(numel(plan.Time), 6);
for index = 1:numel(plan.Time)
    if index == 1 || norm(position(index,:) - position(index-1,:)) > 1e-10
        target = [plan.ToolRotation, position(index,:)' - plan.ToolRotation * padCenter(:); 0 0 0 1];
        next = ik('ToolCarrier', target, [1 1 1 4 4 4], configuration);
        actual = getTransform(robot, next, 'ToolCarrier');
        translationError = norm(target(1:3,4) - actual(1:3,4));
        rotationError = norm(target(1:3,1:3) - actual(1:3,1:3), 'fro');
        assert(translationError < 2e-4 && rotationError < 2e-3, ...
            'IK failed at %.2f s (%.2f mm, rotation residual %.4g).', ...
            plan.Time(index), 1e3*translationError, rotationError);
        if index > 1
            assert(norm(next-configuration, inf) < 0.15, ...
                'IK branch changed at %.2f s.', plan.Time(index));
        end
        configuration = next;
    end
    plan.Angles(index,:) = configuration';
end
plan.JawForce = 7*(smoothStep(progress(plan.Time, plan.CloseWindow)) - ...
    smoothStep(progress(plan.Time, plan.ReleaseWindow)));
end

function y = progress(t, window)
y = min(max((t-window(1))/(window(2)-window(1)), 0), 1);
end

function value = smoothStep(x)
value = x.^3 .* (10 + x.*(-15 + 6*x));
end
