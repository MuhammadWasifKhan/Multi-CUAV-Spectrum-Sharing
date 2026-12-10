function Results=run_fig02_unlicensed_power(varargin)
% Proposed-only unlicensed power: FINAL seven-block IAPR.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root);addpath(fullfile(root,'functions'));
Results=iapr_run_experiment('02',varargin{:});
end
