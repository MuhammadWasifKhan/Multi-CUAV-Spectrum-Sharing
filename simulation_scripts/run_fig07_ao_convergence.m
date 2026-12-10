function Results=run_fig07_ao_convergence(varargin)
% Proposed-only ao convergence: FINAL seven-block IAPR.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root);addpath(fullfile(root,'functions'));
Results=iapr_run_experiment('07',varargin{:});
end
