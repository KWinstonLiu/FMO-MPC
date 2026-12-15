% First-Move-Oriented Model Predictive Control
%
% Controller
%   fmo_prepare  - Vehicle dynamics, frozen matrices and nonlinear correction.
%   fmo_control  - Apply the first input and shift the warm start.
%   fmo_frame    - Record one controller update.
%   fmo_unpack   - Validate trajectories and compute performance metrics.
%
% Simulink
%   build_stage1 - Construct the four-wheel closed loop.
%   build_stage2 - Construct the 14-DOF or 3-DOF closed loop.
%   fmo2_car     - Connect steering and pedal interfaces.
%   fmo2_dual    - Connect the dual-track body and wheel forces.
