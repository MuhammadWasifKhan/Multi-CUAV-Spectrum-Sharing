function Results=run_fig03_pbs_power(varargin)
% Proposed-only pbs power: FINAL seven-block IAPR.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root);addpath(fullfile(root,'functions'));
Results=iapr_run_experiment('03',varargin{:});
end
