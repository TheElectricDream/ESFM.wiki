# io.read_calibration

*File `+io/read_calibration.m` · 57 lines · package `+io`*

| ℹ️ **Standard Technique** |
| --- |
| This function implements a known method or plain bookkeeping; the novelty of the pipeline lies elsewhere. |

## What It Does

Reads the camera's intrinsic calibration from the OpenCV XML file named in `cfg.camera` and returns a `cam` struct with the focal lengths, the principal point, the first two distortion coefficients and the image size. The pipeline uses it to undistort every event and to project 3-D points into the image.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–10*

```matlab
function [cam] = read_calibration(camera_cfg)
    %   Imports the camera calibration XML file to
    %   undistort events downstream
    %
    %   Inputs: 
    %       CAMERA_CFG -> Struct, contains XML filename.
    %     
    %   Outputs:
    %       CAM -> Struct, contains imported intrinsics.
    
```

Takes the `camera` section of the configuration and returns the struct the help block describes.

### 2. Where The XML Is

*Lines 11–14*

```matlab
    % Define path
    xml_path = fullfile(fileparts(which('config')),...
        camera_cfg.calibration_xml);

```

The calibration file lives next to `config.m`: `which('config')` finds that file on the MATLAB path and `fileparts` keeps its folder, so the pipeline finds the XML whatever the current folder is.

### 3. Stop If The File Is Missing

*Lines 15–21*

```matlab
    % Pass an error to the user if there is no calibration file
    if ~exist(xml_path,'file')
        errMsg = sprintf('No XML calibration file found at:\n%s', xml_path);
        errordlg(errMsg, 'Calibration File Missing', 'modal');
        error('read_calibration:MissingFile', '%s', errMsg);
    end

```

If the file does not exist an error dialog is shown (when MATLAB has a desktop) and an error with a clear message stops the run; nothing downstream can work without the intrinsics.

### 4. Read The Whole File As Text

*Lines 22–24*

```matlab
    % Read the file
    text = fileread(xml_path);

```

`fileread` returns the XML as one character array; the values are then pulled out with regular expressions rather than an XML parser, which keeps the function dependency-free.

### 5. Find The Two Matrices

*Lines 25–33*

```matlab
    % Extract the relevant data
    K_tok = regexp(text, '<camera_matrix.*?<data>(.*?)</data>',...
        'tokens', 'once');
    d_tok = regexp(text, '<distortion_coefficients.*?<data>(.*?)</data>',...
        'tokens', 'once');
    if isempty(K_tok) || isempty(d_tok)
        error('io:read_calibration', ...
            'Calibration XML "%s" has no camera_matrix/distortion_coefficients block.', xml_path);
    end
```

Two regular expressions find the `<data>` block inside `<camera_matrix>` and inside `<distortion_coefficients>`. The `.*?` parts match across lines lazily, so the first `<data>` after each tag is taken. If either is missing the file is not a camera calibration and an error says so.

### 6. Numbers From The Matched Text

*Lines 34–36*

```matlab
    K = sscanf(K_tok{1}, '%f');
    d = sscanf(d_tok{1}, '%f');

```

`sscanf` with `%f` reads every number in the matched text into a vector: nine numbers for the 3×3 camera matrix (row by row) and the distortion coefficients.

### 7. The Intrinsics

*Lines 37–44*

```matlab
    % Store the data in the cam structure
    cam.focal     = [K(1) K(5)];
    cam.principal = [K(3) K(6)];
    cam.k1        = d(1);
    if numel(d) >= 2
        cam.k2 = d(2); 
    end

```

Of the camera matrix `[fx 0 cx; 0 fy cy; 0 0 1]`, stored row by row, element 1 is fx, 5 is fy, 3 is cx and 6 is cy. The first distortion coefficient is k1; k2 is stored when the file has at least two.

### 8. The Image Size

*Lines 45–53*

```matlab
    % The sensor size is stored alongside the intrinsics
    w_tok = regexp(text, '<image_width>\s*(\d+)', 'tokens', 'once');
    h_tok = regexp(text, '<image_height>\s*(\d+)', 'tokens', 'once');
    if isempty(w_tok) || isempty(h_tok)
        error('io:read_calibration', ...
            'Calibration XML "%s" has no image_width/image_height.', xml_path);
    end
    cam.image_size = [str2double(w_tok{1}) str2double(h_tok{1})];  % [width height] [px]

```

Width and height are read from their own tags and kept as `[width height]` in pixels; the association gates and the live views use them to know when a prediction is outside the image.

### 9. Report What Was Loaded

*Lines 54–57*

```matlab
    % Print a success message
    fprintf(['Calibration Loaded: f = [%.2f %.2f], c = [%.2f %.2f],'...
        ' k = [%.5f %.5f]\n'], cam.focal, cam.principal, cam.k1, cam.k2);
end
```

One line in the console with the numbers that were read, so a wrong file is noticed at once.

## Parameters It Reads

From [[config|config]], with the value there and its description:

| parameter | default | meaning |
| --- | --- | --- |
| `cfg.camera.calibration_xml` | | (not a config.m value) |
## Called By

- [[main|main]]

---
*Generated by `documentation/_tools/make_docs.py` from `+io/read_calibration.m` and `documentation/_src/io-read_calibration.txt`.*
