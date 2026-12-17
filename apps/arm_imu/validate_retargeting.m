function report = validate_retargeting()
%VALIDATE_RETARGETING Run the current seven-joint offline numerical checks.
%   Uses Python's standard library; does not compile firmware, connect J-Link
%   or execute MCU code. The former six-joint solver and its historical
%   retargeting_validation.csv do not validate the current seven-joint model.
%   Returns the text report, rather than the former six-joint results table.

root = fileparts(mfilename('fullpath'));
script = fullfile(root, 'validate_position_ik.py');
[status, report] = system(sprintf('python -B "%s"', script));
fprintf('%s', report);
if status ~= 0
    error('arm_imu:OfflineValidationFailed', ...
        'Offline reference check failed (exit %d). Ensure Python is on PATH and inspect the report above.', status);
end
end
