function [position, speed] = electrical_encoder(actual, actualSpeed, valid, settings)
% Equivalent angle and speed feedback channels for a sampled encoder interface.
% The speed channel represents the quantized output of a low-latency rate
% estimator. Encoder edge timing and the estimator internals are abstracted.
%#codegen
persistent former
quantized = settings(1)*round(actual/settings(1));
if isempty(former)
    former = quantized;
end
if valid > 0.5
    former = quantized;
    speed = settings(2)*round(actualSpeed/settings(2));
else
    speed = 0;
end
position = former;
end
