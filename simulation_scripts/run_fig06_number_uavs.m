function Results=run_fig06_number_uavs(varargin)
% Proposed-only number uavs: FINAL seven-block IAPR.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root);addpath(fullfile(root,'functions'));
Results=iapr_run_experiment('06',varargin{:});
end
