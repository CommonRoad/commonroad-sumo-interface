# The SUMO-Manager server
The [commonroad-sumo-manager](https://gitlab.lrz.de/cps/commonroad-sumo-manager) repository provides user interface for the simulation of CommonRoad scenarios using SUMO. It uses the docker image of this repository. To build the docker image, folow the following steps

## Get an SSH key to Gitlab
The docker image uses the [develop branch](https://gitlab.lrz.de/cps/commonroad-map-tool/-/tree/develop) of the private repository [commonroad-map-tool](https://gitlab.lrz.de/cps/commonroad-map-tool). To grant access for the docker during the build to pull this repository, you need to set up an SSH key and pass it to the docker during the build. 
1.  [Create an ssh key](https://gitlab.lrz.de/help/ssh/README#ed25519-ssh-keys)
2.  [Add SSH key to your or to the organization's account](https://gitlab.lrz.de/help/ssh/README#adding-an-ssh-key-to-your-gitlab-account)

## Create new SSL certificate
The Docker image uses secure gRPC communication, which requires SSL certificate. If you are up to release a new version of the docker image, you should create a new SSL certificate. To do it, run the following command 
```bash
openssl req -newkey rsa:2048 -nodes -days 3650 -keyout ./sumo_manager_server/server.key -x509 -out ./sumo_manager_server/server.crt
```
**Important notes:** 
* During the generation set the **CommonName** of the certificate to **localhost**
* If you release a new version with a new SSL key, don't forget to update the SSL certificate in the [commonroad-sumo-manager](https://gitlab.lrz.de/cps/commonroad-sumo-manager) repository

## Build the Docker image
Replace `<path_to_the_private_key>` with the path to the key file you generated in "Create an ssh key" above.
Call the following command from this folder
~~~bash
SSH_PRIVATE_KEY=$(cat <path_to_the_private_key>)
docker build --build-arg SSH_PRIVATE_KEY="${SSH_PRIVATE_KEY}" -t gitlab.lrz.de:5005/cps/commonroad-sumo-manager:<version> -f Dockerfile ..
~~~

## Use the Docker image
Please refer to the [commonroad-sumo-manager](https://gitlab.lrz.de/cps/commonroad-sumo-manager) repository

[1] _Moritz Klischat, Octav Dragoi, Mostafa Eissa, and Matthias Althoff, Coupling SUMO with a Motion Planning Framework for Automated Vehicles, SUMO 2019: Simulating Connected Urban Mobility_