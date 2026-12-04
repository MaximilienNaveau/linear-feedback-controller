{
  description = "RosControl linear feedback controller with pal base estimator and RosTopics external interface.";

  inputs.gepetto.url = "github:gepetto/nix";

  outputs =
    inputs:
    inputs.gepetto.lib.mkFlakoboros inputs (
      { lib, ... }:
      {
        rosOverrideAttrs.linear-feedback-controller =
          { pkgs-final, drv-prev, ... }:
          {
            src = lib.fileset.toSource {
              root = ./.;
              fileset = lib.fileset.unions [
                ./cmake
                ./CMakeLists.txt
                ./config
                ./controller_plugins.xml
                ./include
                ./launch
                ./LICENSE
                ./package.xml
                ./src
                ./tests
              ];
            };
            # test_linear_feedback_controller_ros runs ROS nodes: they log in
            # $HOME and load the RMW and type supports at run time, as in a
            # sourced ROS environment.
            nativeCheckInputs = (drv-prev.nativeCheckInputs or [ ]) ++ [
              pkgs-final.writableTmpDirAsHomeHook
            ];
            preCheck = (drv-prev.preCheck or "") + ''
              export LD_LIBRARY_PATH="''${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}''${AMENT_PREFIX_PATH//://lib:}/lib"
            '';
          };
      }
    );
}
