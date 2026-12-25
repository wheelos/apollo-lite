variable "IMAGE_REPO" {
  default = ""
}

variable "RELEASE_VERSION" {
  default = ""
}

variable "CACHE_REGISTRY" {
  default = ""
}

variable "GEOLOC" {
  default = "cn"
}

variable "BAZEL_VERSION" {
  default = "8.8.1"
}

variable "LOCAL_HTTP_ADDR" {
  default = ""
}

function "repo" {
  params = []
  result = IMAGE_REPO != "" ? IMAGE_REPO : (GEOLOC == "cn" ? "registry.cn-hangzhou.aliyuncs.com/wheelos/apollo-lite" : "wheelos/apollo-lite")
}

group "default" {
  targets = ["cpu", "test-cpu", "runtime-cpu"]
}

target "_common" {
  context = "."
  dockerfile = "docker/build/Dockerfile"
  platforms = ["linux/amd64"]
  args = {
    GEOLOC = GEOLOC
    BAZEL_VERSION = BAZEL_VERSION
  }
  output = ["type=docker"]
}

target "cpu" {
  inherits = ["_common"]
  target = "dev-cpu"
  tags = RELEASE_VERSION == "" ? ["${repo()}:dev-x86_64-22.04-cpu"] : ["${repo()}:${RELEASE_VERSION}-amd64-u22-cpu"]
  cache-from = CACHE_REGISTRY == "" ? [] : ["type=registry,ref=${CACHE_REGISTRY}/apollo-lite:cache-dev-amd64-cpu-u22"]
  cache-to = CACHE_REGISTRY == "" ? [] : ["type=registry,ref=${CACHE_REGISTRY}/apollo-lite:cache-dev-amd64-cpu-u22,mode=max"]
}

target "test-cpu" {
  inherits = ["_common"]
  target = "test-cpu"
  tags = RELEASE_VERSION == "" ? ["${repo()}:test-x86_64-22.04-cpu"] : ["${repo()}:${RELEASE_VERSION}-test-amd64-u22-cpu"]
  cache-from = CACHE_REGISTRY == "" ? [] : ["type=registry,ref=${CACHE_REGISTRY}/apollo-lite:cache-test-amd64-cpu-u22"]
  cache-to = CACHE_REGISTRY == "" ? [] : ["type=registry,ref=${CACHE_REGISTRY}/apollo-lite:cache-test-amd64-cpu-u22,mode=max"]
}

target "runtime-cpu" {
  inherits = ["_common"]
  target = "runtime"
  tags = RELEASE_VERSION == "" ? ["${repo()}:runtime-x86_64-22.04-cpu"] : ["${repo()}:${RELEASE_VERSION}-runtime-amd64-u22-cpu"]
  cache-from = CACHE_REGISTRY == "" ? [] : ["type=registry,ref=${CACHE_REGISTRY}/apollo-lite:cache-runtime-amd64-cpu-u22"]
  cache-to = CACHE_REGISTRY == "" ? [] : ["type=registry,ref=${CACHE_REGISTRY}/apollo-lite:cache-runtime-amd64-cpu-u22,mode=max"]
}

target "hw-media" {
  inherits = ["_common"]
  target = "dev-hw-media"
  tags = RELEASE_VERSION == "" ? ["${repo()}:dev-x86_64-22.04-hw-media"] : ["${repo()}:${RELEASE_VERSION}-amd64-u22-hw-media"]
  cache-from = CACHE_REGISTRY == "" ? [] : ["type=registry,ref=${CACHE_REGISTRY}/apollo-lite:cache-dev-amd64-hw-media-u22"]
  cache-to = CACHE_REGISTRY == "" ? [] : ["type=registry,ref=${CACHE_REGISTRY}/apollo-lite:cache-dev-amd64-hw-media-u22,mode=max"]
}

target "algo-gpu" {
  inherits = ["_common"]
  target = "dev-algo-gpu"
  args = {
    BASE_IMAGE = "nvidia/cuda:12.8.1-cudnn-devel-ubuntu22.04"
  }
  tags = RELEASE_VERSION == "" ? ["${repo()}:dev-x86_64-22.04-gpu"] : ["${repo()}:${RELEASE_VERSION}-amd64-u22-cuda12.8"]
  cache-from = CACHE_REGISTRY == "" ? [] : ["type=registry,ref=${CACHE_REGISTRY}/apollo-lite:cache-dev-amd64-cuda-u22"]
  cache-to = CACHE_REGISTRY == "" ? [] : ["type=registry,ref=${CACHE_REGISTRY}/apollo-lite:cache-dev-amd64-cuda-u22,mode=max"]
}

target "orin" {
  inherits = ["_common"]
  platforms = ["linux/arm64"]
  target = "dev-orin-jp621"
  args = {
    BASE_IMAGE = "nvcr.io/nvidia/l4t-tensorrt:r10.3.0-devel"
    LOCAL_HTTP_ADDR = LOCAL_HTTP_ADDR
  }
  tags = RELEASE_VERSION == "" ? ["${repo()}:dev-orin-jp6.2.1"] : ["${repo()}:${RELEASE_VERSION}-orin-jp6.2.1-l4t36.4.3"]
  cache-from = CACHE_REGISTRY == "" ? [] : ["type=registry,ref=${CACHE_REGISTRY}/apollo-lite:cache-dev-orin-jp621-l4t3643"]
  cache-to = CACHE_REGISTRY == "" ? [] : ["type=registry,ref=${CACHE_REGISTRY}/apollo-lite:cache-dev-orin-jp621-l4t3643,mode=max"]
}
