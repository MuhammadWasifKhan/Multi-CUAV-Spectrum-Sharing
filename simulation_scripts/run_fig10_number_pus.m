function Results=run_fig10_number_pus(varargin)
% Proposed-only number pus: FINAL seven-block IAPR.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root);addpath(fullfile(root,'functions'));
Results=iapr_run_experiment('10',varargin{:});
end
