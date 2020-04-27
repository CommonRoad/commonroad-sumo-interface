import docker
import docker.errors as errors
from docker.models.images import Image
from docker.models.containers import Container
from threading import Thread
from typing import List
import datetime

from packaging import version

__author__ = "Peter Kocsis"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__version__ = "1.0.0"
__maintainer__ = "Peter Kocsis"
__email__ = "commonroad-i06@in.tum.de"
__status__ = "Testing"


def handle_docker_exception(func):
    def func_wrapper(*args, **kwargs):
        try:
            return func(*args, **kwargs)
        except errors.NotFound as e:
            print(e.explanation)
            pass
        except errors.APIError as e:
            print("Docker API error occured: {}".format(e.explanation))
            raise e
        return None

    return func_wrapper


class DockerRunner:
    DOCKER_TAG_DELIMITER = ':'
    DOCKER_REPO_DELIMITER = '/'
    DOCKER_CONTAINER_NAME_DELIMITER = '-'
    DOCKER_IMAGE_TAG_PREFIX = 'ver'

    class DockerLogHandler(Thread):

        def __init__(self, log_generator):
            super().__init__()
            self.log_generator = log_generator

        def __del__(self):
            self.stop()

        def run(self):
            print("Starting Docker logger")
            for log in self.log_generator:
                print("DockerMsg: {}".format(log.decode("utf-8")), end='')
            print("Docker logger ended")

        def stop(self):
            print("Stopping Docker logger")
            self.log_generator.close()
            print("Docker logger stopped")

    class DockerStatus:
        CREATED = 'created'
        RESTARTING = 'restarting'
        RUNNING = 'running'
        REMOVING = 'removing'
        PAUSED = 'paused'
        EXITED = 'exited'
        DEAD = 'dead'

    def __init__(self, image_name: str, image_version: str = None):
        self.client = docker.DockerClient()
        self.version = self.get_version()

        self.image_name = image_name

        if image_version is None:
            self.image = self.get_image(self.image_name)
            self.image_tag = self.get_latest_tag(self.image)
            self.image_full_name = self.image_name + self.DOCKER_TAG_DELIMITER + self.image_tag
        else:
            self.image_tag = image_version
            self.image_full_name = self.image_name + self.DOCKER_TAG_DELIMITER + self.image_tag
            self.image = self.get_image(self.image_full_name)

        self.container_name = self.image_full_name \
            .replace(self.DOCKER_TAG_DELIMITER, self.DOCKER_CONTAINER_NAME_DELIMITER) \
            .replace(self.DOCKER_REPO_DELIMITER, self.DOCKER_CONTAINER_NAME_DELIMITER)

        self.container = self.get_fresh_container(self.container_name)
        self.docker_logger: DockerRunner.DockerLogHandler or None = None

    def __del__(self):
        self.stop()
        # if self.docker_logger is not None:
        #     self.docker_logger.stop()

    @handle_docker_exception
    def get_version(self):
        return self.client.version()

    @staticmethod
    def get_latest_tag(image) -> str:
        image_name_delimiter = DockerRunner.DOCKER_TAG_DELIMITER + DockerRunner.DOCKER_IMAGE_TAG_PREFIX
        tags = image.tags
        splited_tags = {tuple(tag.split(image_name_delimiter)) for tag in tags}
        versions = {tag_value[1] if len(tag_value) == 2 else None for tag_value in splited_tags}
        if all(v is None for v in versions):
            return 'latest'
        else:
            latest_version = max(versions, key=lambda x: version.parse(x))
            return DockerRunner.DOCKER_IMAGE_TAG_PREFIX + latest_version

    def get_image(self, image_full_name: str) -> Image:
        image = self.query_image(image_full_name)
        if image is None:
            print("Image {} not found, pulling it".format(image_full_name))
            image = self.pull_image(image_full_name)
            print("Image {} pulled".format(image_full_name))
        else:
            print("Image {} found".format(image_full_name))
        return image

    @handle_docker_exception
    def query_image(self, image_full_name: str) -> Image or None:
        image_list = self.client.images.list(name=image_full_name)
        if len(image_list) == 0:
            return None
        else:
            return image_list[0]

    @handle_docker_exception
    def pull_image(self, image_full_name: str) -> Image:
        image = self.client.images.pull(image_full_name)
        if image is None:
            raise errors.NotFound("Can't pull, image {} not found".format(image_full_name))
        return image

    def get_fresh_container(self, container_name: str) -> Container:
        container = self.query_container(container_name)
        if container is None:
            print("Container {} not found, creating it".format(container_name))
        else:
            status = container.status
            if self.DockerStatus.CREATED == status:
                print('Unused docker container found, removing it')
                self.remove_container(container)
                print("Container {} stopped and removed".format(container_name))
            elif self.DockerStatus.RESTARTING == status:
                print('Restarting docker container found, stopping it and removing it')
                self.stop_container(container)
                self.remove_container(container)
                print("Container {} stopped and removed".format(container_name))
            elif self.DockerStatus.RUNNING == status:
                print('Running docker container found, stopping and removing it')
                self.stop_container(container)
                self.remove_container(container)
                print("Container {} stopped and removed".format(container_name))
            elif self.DockerStatus.REMOVING == status:
                print('Removing docker container found')
            elif self.DockerStatus.PAUSED == status:
                print('Paused docker container found, stopping and removing it')
                self.stop_container(container)
                self.remove_container(container)
                print("Container {} stopped and removed".format(container_name))
            elif self.DockerStatus.EXITED == status:
                print('Exited docker container found, removing it')
                self.remove_container(container)
            elif self.DockerStatus.DEAD == status:
                print('Paused docker container found, removing it')
                self.remove_container(container)
        container = self.create_container(container_name)
        print("Container {} created".format(container_name))
        return container

    @handle_docker_exception
    def query_container(self, container_name: str) -> Container:
        return self.client.containers.get(container_name)

    @handle_docker_exception
    def create_container(self, container_name: str) -> Container:
        return self.client.containers.create(self.image_full_name, name=container_name)

    @handle_docker_exception
    def remove_container(self, container: Container):
        container.remove()

    def start(self):
        self.container.start()
        self.container.reload()
        self.docker_logger = DockerRunner.DockerLogHandler(self.container.logs(stream=True, timestamps=True))
        self.docker_logger.start()
        print("Container {} started with ID: {}".format(self.container_name, self.container.id))

    def stop(self):
        self.stop_container(self.container)
        self.docker_logger.stop()
        print("Container {} stopped".format(self.container_name, self.container.id))

    @handle_docker_exception
    def stop_container(self, container):
        container.kill()
        container.wait()
        container.reload()

    @handle_docker_exception
    def get_ip(self) -> str:
        ip_address = self.container.attrs["NetworkSettings"]["IPAddress"]
        return ip_address

    @handle_docker_exception
    def get_exposed_ports(self) -> List[str]:
        exposed_ports = self.container.ports.keys()
        exposed_ports = {port.split('/')[0] for port in exposed_ports}
        return list(exposed_ports)
