function Results=run_fig05_flight_time(varargin)
% Proposed-only flight time: FINAL seven-block IAPR.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root);addpath(fullfile(root,'functions'));
Results=iapr_run_experiment('05',varargin{:});
end
