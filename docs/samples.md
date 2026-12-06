# Samples {#samples}
Once you have conquered the HelloWorld example, you should start looking
at ReBox3d's samples application. The samples application is a testing framework and demo
environment. Here are some of the features:
- Camera with pan and zoom
- Mouse dragging of dynamic bodies
- Many samples in a tree view
- GUI for selecting samples, parameter tuning, and debug drawing options
- Pause and single step simulation
- Multithreading and performance data

![ReBox3d Samples](images/samples.png)

The samples application has many examples of ReBox3d usage in the test cases and the
framework itself. I encourage you to explore and tinker with the samples
as you learn ReBox3d.

Note: the sample application is written using [GLFW](https://www.glfw.org) and
[imgui](https://github.com/ocornut/imgui).
The samples app is not part of the ReBox3d library. The ReBox3d library is agnostic about rendering.
As shown by the HelloWorld example, you don't need a renderer to use ReBox3d.
