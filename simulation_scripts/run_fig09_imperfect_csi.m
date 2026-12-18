function Results=run_fig09_imperfect_csi(varargin)
% Proposed-only imperfect csi: FINAL seven-block IAPR.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root);addpath(fullfile(root,'functions'));
Results=iapr_run_experiment('09',varargin{:});
end
