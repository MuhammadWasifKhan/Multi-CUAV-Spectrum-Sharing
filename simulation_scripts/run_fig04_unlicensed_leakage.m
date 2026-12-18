function Results=run_fig04_unlicensed_leakage(varargin)
% Proposed-only unlicensed leakage: FINAL seven-block IAPR.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root);addpath(fullfile(root,'functions'));
Results=iapr_run_experiment('04',varargin{:});
end
