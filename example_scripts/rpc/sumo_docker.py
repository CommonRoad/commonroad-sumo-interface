import docker
import docker.errors as errors

from packaging import version

__author__ = "Peter Kocsis"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__version__ = "1.0.0"
__maintainer__ = "Peter Kocsis"
__email__ = "commonroad-i06@in.tum.de"
__status__ = "Testing"

# Requires sudo privilege

class SumoDocker:

    def __init__(self, version: str = None, image_name: str = "sumo-interface-test"):
        self.client = docker.DockerClient()
        self.image_name = image_name
        if version is None:
            self.image_tag = self.get_latest_tag(self.image_name)
        else:
            self.image_tag = version

        self.image_full_name = self.image_name + self.image_tag



    def get_latest_tag(self, image_name) -> str:
        image = self.get_image(image_name)

        image_name_prefix = image_name + ":ver."
        tags = image.tags
        versions = {x.replace(image_name_prefix, "") for x in tags}
        latest_version = max(versions, key=lambda x: version.parse(x))
        return image_name_prefix + latest_version

    def get_image(self, image_name):
        image = None
        try:
            images = self.client.images.list(name=image_name)
            if len(images) == 0:
                print("SUMO docker image not found, you need to pull one before using it!")
            else:
                image = images[0]
        except errors.NotFound as e:

            pass
        except errors.APIError as e:
            print("Can't get SUMO docker image: {}".format(e.explanation))
            pass
        return image


    def run(self):
        self.client.containers.run(self.image_full_name, name=self.image_full_name.replace(":","-"), )


    def get_IP(self) -> str:
        container = self.client.containers.get(self.image_full_name)
        ip_add = container.attrs["NetworkSettings"]["IPAddress"]
        return ip_add