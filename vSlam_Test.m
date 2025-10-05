intrinsics = cameraParams.Intrinsics; %Intrinsic camera parameters of my phone's camera calculated by the MATLAB Camera Calibration app
imuParams = factorIMUParameters(SampleRate=100, ...
                                GyroscopeNoise=6.93e-5*eye(3), ...
                                GyroscopeBiasNoise=1.5e-9*eye(3), ...
                                AccelerometerNoise=2.9e-6*eye(3), ...
                                AccelerometerBiasNoise=diag([9.62e-9,9.62e-9,2.17e-8]), ...
                                ReferenceFrame="ENU");

vslam = monovslam(intrinsics,imuParams, ...
                  MaxNumPoints=1500, ...
                  SkipMaxFrames=20, ...
                  TrackFeatureRange=[30,100], ...
                  LoopClosureThreshold=100, ...
                  CameraToIMUTransform=rigidtform3d, ...
                  NumPosesThreshold=30, ...
                  AlignmentFraction=0.8);

% Check if a mobiledev object already exists
if exist('phoneData', 'var') && isvalid(phoneData) && phoneData.Connected
    disp('Already connected to the mobile device.');
else
    % Create a new mobiledev object
    phoneData = mobiledev; % This will connect to the device
    disp('Connected to the mobile device.');
end

phoneData.Logging = 1; %Begin transmitting the values from the phone to this program

% Check if a camera object already exists
if exist('phoneCamera', 'var') && isvalid(phoneCamera)
    disp('Already connected to the phone camera.');
else
    % Create a new mobiledev object
    phoneCamera = camera(phoneData, "back"); % This will connect to the device
    disp('Connected to the phone camera.');
end

phoneCamera.Resolution = '640x480';

while true
    % Capture image and IMU data
    img = snapshot(phoneCamera, "immediate");
    orientation = phoneData.Orientation; % Get orientation data
    acceleration = phoneData.Acceleration;

    img = imresize(img, [8064, 4536]);

    % Add frame to the SLAM object
    addFrame(vslam, img, orientation, acceleration); % Assuming gyro and accel are in the correct order

    % Visualize the results
    if hasNewKeyFrame(vslam)
        plot(vslam);
    end

    pause(0.1); % Adjust based on your frame rate
end