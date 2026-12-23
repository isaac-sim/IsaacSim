# Isaac Sim Viewer host

Run `isaacsim-cli run applications.sim_viewer.host` to serve the simulation without building the frontend.
Use `applications.sim_viewer` for the complete viewer, including its client.

This target includes the host code and sample scenes. It uses HTTP presentation and the web backend. Pass `-- --renderer lite.gl` to use OpenGL.
