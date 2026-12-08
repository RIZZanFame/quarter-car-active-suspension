function out = model1(p)
%MODEL1 Compatibility wrapper for the shared displacement-form plant.

if nargin < 1 || isempty(p)
    p = params();
end
out = quarter_car_displacement(p);
end
