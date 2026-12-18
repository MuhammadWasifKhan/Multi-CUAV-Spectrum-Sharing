function Results=run_fig08_trajectories(varargin)
% Proposed-only trajectories: FINAL seven-block IAPR.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root);addpath(fullfile(root,'functions'));
Results=iapr_run_experiment('08',varargin{:});
end
