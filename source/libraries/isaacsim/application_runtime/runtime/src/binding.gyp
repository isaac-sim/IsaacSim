{
  "targets": [{
    "target_name": "texture_transport",
    "sources": ["TextureTransport.cpp"],
    "cflags_cc": ["-std=c++17", "-fexceptions"],
    "cflags_cc!": ["-fno-exceptions"],
    "defines": ["NAPI_VERSION=8"]
  }]
}
