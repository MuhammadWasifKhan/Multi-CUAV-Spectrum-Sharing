function Results=run_fig01_number_wus(varargin)
% Proposed-only number wus: FINAL seven-block IAPR.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root);addpath(fullfile(root,'functions'));
Results=iapr_run_experiment('01',varargin{:});
end
