function r = overcurrent_report(t, iq, Imax)
% OVERCURRENT_REPORT  Monitor only: how far and how long the actual current exceeds a limit.
%   r = overcurrent_report(t, iq, Imax)
%   t    time vector [s] (logged simulation time, may be non-uniform)
%   iq   actual current [A], same length as t (any current signal: iq, |i_dq|, ...)
%   Imax limit [A] (e.g. p.Imax, the current COMMAND limit)
%   r.max_abs_iq_A  max |iq|
%   r.time_over_ms  total time with |iq| > Imax (sample-and-hold sum over intervals)
%   r.first_over_s  first time |iq| > Imax, NaN if never
% Nothing is limited or failed here; the model has no over-current protection (docs/03 3.1).
% Generic on purpose so stage 2 and stage 3 can call it on their own logs.
t = t(:); iq = iq(:);
assert(numel(t) == numel(iq), 'overcurrent_report: t and iq must have the same length');
over = abs(iq) > Imax;
r.max_abs_iq_A = max(abs(iq));
if numel(t) > 1
    r.time_over_ms = sum(diff(t) .* over(1:end-1)) * 1e3;
else
    r.time_over_ms = 0;
end
k = find(over, 1);
if isempty(k), r.first_over_s = NaN; else, r.first_over_s = t(k); end
end
