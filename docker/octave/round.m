function y = round(x, n)
% MATLAB-compatible round(x, n) (round to n decimal digits) used by the
% upstream scripts (N = round(T/dt, 0) + 1); Octave 7 only has round(x).
    if nargin < 2
        y = builtin('round', x);
    else
        y = builtin('round', x .* 10.^n) ./ 10.^n;
    end
end
